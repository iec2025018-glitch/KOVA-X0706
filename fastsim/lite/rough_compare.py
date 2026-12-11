#!/usr/bin/env python3
"""Rough-terrain sim-to-sim check (lite2): replay Gazebo command logs in lite and compare.

    python3 rough_compare.py [log.jsonl ...]     -> results/rough_compare.md / .json

Default logs: ../gz_logs/rough_rubicon.jsonl (gz/rough_traj.py, back-to-back 23 s schedule) and every
../gz_logs/rough_set_*.jsonl (gz/rough_set.py: forward, spin +, crab left / right, arc, reverse, spin -, each after a
stop; spots A / B / C on Rubicon, F = flat masqiller_test world, A2 = repeat of A, R = the rough_traj spot).

Terrain: the RoboTerrain Rubicon Heightmap.png (513 x 513, 37.5 x 37.5 x 5 m, centred at 0) with the wheel-envelope
dilation, or Flat() for the masqiller_test world. The gz world also has rock colliders and chassis contacts; lite has
neither. NOTE: the PNG is 8-bit, i.e. 5 m / 255 = 19.6 mm height steps over 73 mm pixels: both simulators see 2 cm
terraces (local 15 deg ramps), which matter for this weak drive (0.105 N m stall torque per wheel at eta 0.297).

Two comparisons per log, for three lite configurations (lite1 = the earlier model: legacy per-module steering gate,
30 ms steering lag, body-plane gravity; lite2 = current default, physical motor; lite2 gz-compat = motor='gz', a port
of the Gazebo motor model's speed-command logic on the 1.5 N m velocity servo):
  open loop  the whole command log replayed from the gz start pose (errors accumulate);
  anchored   lite re-anchored to the gz pose / steering / wheel speeds at every command change, so each maneuver is
             judged on its own (distance and yaw change per maneuver, gz vs lite).
Acceptance thresholds: see ACCEPT below and the md.
"""
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(HERE))
from masq_lite import MasqLite                 # noqa: E402
from terrain import HeightField, Flat          # noqa: E402

PNG = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/roboterrain/rubicon/materials/textures/Heightmap.png')
LOGS = os.path.join(os.path.dirname(HERE), 'gz_logs')
OUT = os.path.join(HERE, 'results')
CONFIGS = {'lite1': dict(driver_rev='legacy', steer_servo='lag30ms', grav_model='plane'),
           'lite2': dict(),
           'lite2_gzcompat': dict(motor='gz')}
# acceptance (per log): open loop pos RMS <= POS_RMS_PER_M x gz path length (0.1 m per 1.4 m) and yaw RMS <= 10 deg;
# anchored: a maneuver passes if gz and lite agree on 'moved' (>= 0.05 m or >= 10 deg) and, when gz moved, distance
# and yaw change are within 25 % (or 0.03 m / 5 deg absolute, for small moves); >= 75 % of maneuvers must pass.
ACCEPT = dict(pos_rms_per_m=0.1 / 1.4, yaw_rms_deg=10.0, ratio=0.25, abs_d=0.03, abs_y=5.0, move_d=0.05, move_y=10.0,
              frac=0.75, flat_ratio=0.15)


def rpy(qw, qx, qy, qz):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def load(log):
    L = [json.loads(l) for l in open(log)]
    head = next(l for l in L if 'start' in l); S = [l for l in L if 't' in l]
    t = np.array([s['t'] for s in S]); t = t - t[0]
    P = np.array([s['pose'] for s in S], float)
    return dict(head=head, t=t, cmd=np.array([s['cmd'] for s in S], float), xy=P[:, 1:3],
                yaw=np.unwrap([rpy(*p[4:8])[2] for p in P]), rp=np.array([rpy(*p[4:8])[:2] for p in P]),
                steer=np.array([s['steer'] for s in S]), wheel=np.array([s['wheel'] for s in S]),
                flat=head.get('world') == 'masqiller_test')


_HF = None


def terrain(flat):
    global _HF
    if flat: return Flat()
    if _HF is None: _HF = HeightField(png=PNG, size_x=37.5, size_y=37.5, z_max=5.0)
    return _HF


def make(g, kw):
    s = MasqLite(1, terrain=terrain(g['flat']), passes=2, **kw)
    s.reset(x=g['xy'][0, 0], y=g['xy'][0, 1], yaw=g['yaw'][0]); s.step(200)     # settle (gz settled 6 s)
    s.pos[0] = g['xy'][0]; s.yaw[0] = g['yaw'][0]
    return s


def segments(g):
    ch = np.where(np.any(np.diff(g['cmd'], axis=0) != 0, axis=1))[0] + 1
    b = [0] + ch.tolist() + [len(g['t']) - 1]
    return list(zip(b[:-1], b[1:]))


def open_loop(g, kw):
    s = make(g, kw); t, cmd = g['t'], g['cmd']
    lx, ly, lyaw, lst = [], [], [], []; k = 0; tl = 0.0
    for _ in range(int(round(t[-1] / s.dt)) + 2):
        while k + 1 < len(t) and t[k + 1] <= tl + 1e-9: k += 1
        s.set_twist(*cmd[k]); lx.append(s.pos[0, 0]); ly.append(s.pos[0, 1]); lyaw.append(s.yaw[0])
        lst.append(s.delta[0].copy()); s.step(); tl += s.dt
    tt = np.arange(len(lx)) * s.dt
    Ix = np.interp(t, tt, lx); Iy = np.interp(t, tt, ly); Iyaw = np.interp(t, tt, np.unwrap(lyaw))
    Ist = np.stack([np.interp(t, tt, np.asarray(lst)[:, j]) for j in range(4)], 1)
    ep = np.hypot(Ix - g['xy'][:, 0], Iy - g['xy'][:, 1]); ey = np.degrees(Iyaw - g['yaw'])
    path = float(np.sum(np.hypot(*np.diff(g['xy'], axis=0).T)))
    return dict(pos_rms=float(np.sqrt(np.mean(ep ** 2))), pos_final=float(ep[-1]), pos_max=float(ep.max()),
                yaw_rms=float(np.sqrt(np.mean(ey ** 2))), yaw_final=float(ey[-1]), gz_path=path,
                lite_path=float(np.sum(np.hypot(np.diff(Ix), np.diff(Iy))))), Ist


def anchored(g, kw):
    s = make(g, kw); out = []
    for a, b in segments(g):
        s.pos[0] = g['xy'][a]; s.yaw[0] = g['yaw'][a]; s.delta[0] = g['steer'][a]; s.steer_cmd[0] = g['steer'][a]
        s.w[0] = g['wheel'][a]
        moving = np.abs(g['wheel'][a]).max() > 0.3
        s.v_ramp[0] = g['cmd'][a - 1] if (a > 0 and moving) else 0.0          # driver ramp state (approx.)
        if s.motor == 'gz': s.gzm['w_c'][0] = g['wheel'][a]; s.gzm['w_out'][0] = g['wheel'][a]
        x0 = s.pos[0].copy(); y0 = s.yaw[0]
        s.set_twist(*g['cmd'][a]); s.step(int(round((g['t'][b] - g['t'][a]) / s.dt)))
        out.append(dict(t0=round(float(g['t'][a]), 2), cmd=g['cmd'][a].tolist(),
                        d_gz=float(np.hypot(*(g['xy'][b] - g['xy'][a]))), d_lite=float(np.hypot(*(s.pos[0] - x0))),
                        y_gz=float(math.degrees(g['yaw'][b] - g['yaw'][a])), y_lite=float(math.degrees(s.yaw[0] - y0))))
    return out


def judge(seg, flat):
    A = ACCEPT; r = A['flat_ratio'] if flat else A['ratio']
    mg = seg['d_gz'] >= A['move_d'] or abs(seg['y_gz']) >= A['move_y']
    ml = seg['d_lite'] >= A['move_d'] or abs(seg['y_lite']) >= A['move_y']
    okd = abs(seg['d_lite'] - seg['d_gz']) <= max(r * seg['d_gz'], A['abs_d'])
    oky = abs(seg['y_lite'] - seg['y_gz']) <= max(r * abs(seg['y_gz']), A['abs_y'])
    return bool(mg == ml and okd and oky)


def main():
    logs = sys.argv[1:] or ([os.path.join(LOGS, 'rough_rubicon.jsonl')] + sorted(glob.glob(os.path.join(LOGS, 'rough_set_*.jsonl'))))
    res = dict(accept=ACCEPT, logs={})
    for log in logs:
        g = load(log); name = os.path.basename(log).replace('.jsonl', '')
        R = dict(flat=g['flat'], spot=g['head'].get('spot', 'rough_traj'), cfg={})
        for cn, kw in CONFIGS.items():
            ol, Ist = open_loop(g, kw); an = [dict(x, ok=judge(x, g['flat'])) for x in anchored(g, kw) if any(x['cmd'])]
            n_ok = sum(x['ok'] for x in an)
            acc = dict(open_loop=bool(ol['pos_rms'] <= ACCEPT['pos_rms_per_m'] * max(ol['gz_path'], 1e-6)
                                      and ol['yaw_rms'] <= ACCEPT['yaw_rms_deg']),
                       maneuvers=bool(n_ok >= ACCEPT['frac'] * len(an)), n_ok=n_ok, n=len(an))
            R['cfg'][cn] = dict(open_loop=ol, anchored=an, accept=acc)
            if cn == 'lite2':      # steering settle per maneuver (all modules within 2 deg of the segment-end angle)
                st = []
                for a, b in segments(g):
                    if not any(g['cmd'][a]): continue
                    row = dict(t0=round(float(g['t'][a]), 2))
                    for lab, arr in (('gz', g['steer']), ('lite', Ist)):
                        fin = arr[b - 1]; ins = np.all(np.abs(arr[a:b] - fin) < math.radians(2), axis=1)
                        lo = np.where(~ins)[0]; row[lab] = float(g['t'][a + lo[-1] + 1] - g['t'][a]) if len(lo) else 0.0
                    st.append(row)
                R['steer_settle'] = st
        res['logs'][name] = R
        print(name, {c: (round(v['open_loop']['pos_rms'], 3), round(v['open_loop']['yaw_rms'], 1),
                         '%d/%d' % (v['accept']['n_ok'], v['accept']['n'])) for c, v in R['cfg'].items()}, flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(res, open(os.path.join(OUT, 'rough_compare.json'), 'w'), indent=1)
    A = ACCEPT
    md = ['# lite vs Gazebo: rough terrain (Rubicon) and flat, lite2', '',
          'Generated by `lite/rough_compare.py`. Gazebo: motor model on (330 rpm, eta 0.297, VNH5019), DART, swerve_driver '
          'with the common steering gate. Lite: same command logs at 100 Hz, same Heightmap.png (no rock colliders).', '',
          '**Acceptance** (per log): open loop pos RMS <= %.3f m per m of gz path (= 0.1 m per 1.4 m) and yaw RMS <= %.0f deg; '
          'anchored maneuvers: gz and lite agree on moved / stalled (>= %.2f m or >= %.0f deg) and distance and yaw change '
          'within %.0f %% (flat: %.0f %%; or %.2f m / %.0f deg absolute), for >= %.0f %% of the maneuvers.'
          % (A['pos_rms_per_m'], A['yaw_rms_deg'], A['move_d'], A['move_y'], 100 * A['ratio'], 100 * A['flat_ratio'],
             A['abs_d'], A['abs_y'], 100 * A['frac']), '',
          '| log (spot) | gz path (m) | config | open loop pos RMS / final (m) | yaw RMS / final (deg) | open loop pass | maneuvers pass |',
          '|---|---|---|---|---|---|---|']
    for name, R in res['logs'].items():
        for cn, v in R['cfg'].items():
            o = v['open_loop']; a = v['accept']
            md.append('| %s (%s) | %.2f | %s | %.3f / %.3f | %.1f / %+.1f | %s | %d / %d %s |' % (
                name, R['spot'], o['gz_path'], cn, o['pos_rms'], o['pos_final'], o['yaw_rms'], o['yaw_final'],
                'yes' if a['open_loop'] else 'no', a['n_ok'], a['n'], 'yes' if a['maneuvers'] else 'no'))
    md += ['', '## Anchored maneuvers: distance (m) and yaw change (deg), gz | lite1 | lite2 | lite2 gz-compat', '',
           '| log | t0 | cmd (vx, vy, wz) | distance gz / l1 / l2 / l2gz | yaw gz / l1 / l2 / l2gz | lite2 pass |', '|---|---|---|---|---|---|']
    for name, R in res['logs'].items():
        segs = zip(*[R['cfg'][c]['anchored'] for c in CONFIGS])
        for s1, s2, s3 in segs:
            md.append('| %s | %.1f | %s | %.3f / %.3f / %.3f / %.3f | %+.1f / %+.1f / %+.1f / %+.1f | %s |' % (
                name, s2['t0'], s2['cmd'], s2['d_gz'], s1['d_lite'], s2['d_lite'], s3['d_lite'],
                s2['y_gz'], s1['y_lite'], s2['y_lite'], s3['y_lite'], 'yes' if s2['ok'] else 'no'))
    md += ['', '## Steering settle per maneuver (s, all modules within 2 deg of the segment-end angle), gz / lite2', '']
    for name, R in res['logs'].items():
        md.append('- %s: %s' % (name, ', '.join('%.1f s: %.2f / %.2f' % (r['t0'], r['gz'], r['lite']) for r in R['steer_settle'])))
    open(os.path.join(OUT, 'rough_compare.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md[:12 + 3 * len(res['logs'])]))


if __name__ == '__main__':
    main()
