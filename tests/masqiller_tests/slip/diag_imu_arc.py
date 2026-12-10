"""Ground-truth checks of two suspected sim artefacts, from a slip_test.py recording that has the 'imux' / 'scmd' rows.

  python3 diag_imu_arc.py data/v330L.jsonl [--scenario flat] [--json out.json]

IMU: on each ramp stop on flat mu 1 in the scenario (a move segment followed by a zero segment), the mean body
     deceleration over the window where GT speed falls from 90 % to 10 % of its cruise value, from
       GT        model pose, central differences (+-40 ms) -> specific force predicted in base_link
                 (R^T (a_w + g z)), minus its own pre-stop mean
       imu       /imu/data, imu_a/b/c (BMI088 units), imu_fused (/imu/data_fused): mean specific-force vector over
                 the window minus the mean over the 0.5 s before the stop, projected on the GT direction
                 (frame independent: a mounting rotation does not change the norm)
       wheel     mean wheel joint velocity x r, slope over the window
ARC / SPIN: per wheel over a steady window of each turning segment: commanded vs actual steer, ideal swerve angle
     for the commanded twist, wheel speed ratio vs ideal, joint effort, motor tau_load / tau_avail / limited,
     GT lateral (axle-direction) wheel speed, and body speed vs command.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze as A  # noqa: E402

TP = A.TP
G = 9.80665
R = 0.04
MOD = {'front_left': (0.1403, 0.238), 'front_right': (0.1403, -0.238),
       'rear_left': (-0.1403, 0.238), 'rear_right': (-0.1403, -0.238)}


def mean(x):
    x = list(x)
    return sum(x) / len(x) if x else float('nan')


def qinv(q):
    return (-q[0], -q[1], -q[2], q[3])


def gt_series(rows, key='masqiller'):
    g = []
    for t, k, d, sc in rows:
        if k == 'gt' and key in d and (not g or t > g[-1][0] + 0.004):
            g.append((t, d[key]))
    return g


def central(ser, i, h=0.04):
    """index range [a, b] around i spanning about +-h"""
    a = b = i
    while a > 0 and ser[i][0] - ser[a - 1][0] <= h:
        a -= 1
    while b + 1 < len(ser) and ser[b + 1][0] - ser[i][0] <= h:
        b += 1
    return a, b


def gt_kin(g):
    """[(t, v_world(3), a_world(3), q)]"""
    vel = []
    for i in range(len(g)):
        a, b = central(g, i)
        if b == a:
            continue
        dt = g[b][0] - g[a][0]
        vel.append((g[i][0], [(g[b][1][q] - g[a][1][q]) / dt for q in range(3)], g[i][1][3:7]))
    out = []
    for i in range(len(vel)):
        a, b = central(vel, i)
        if b == a:
            continue
        dt = vel[b][0] - vel[a][0]
        out.append((vel[i][0], vel[i][1], [(vel[b][1][q] - vel[a][1][q]) / dt for q in range(3)], vel[i][2]))
    return out


def marks(rows):
    t_drive, segs, cur = None, [], None
    for t, k, d, sc in rows:
        if k == 'mark' and d.get('ev') == 'drive':
            t_drive = d['t']
        elif k == 'mark' and d.get('ev') == 'seg':
            segs.append((t, d['v']))
        elif k == 'mark' and d.get('ev') == 'end':
            segs.append((t, None))
    return t_drive, segs


def window(rows, k, t0, t1):
    return [(t, d) for t, kk, d, sc in rows if kk == k and t0 <= t <= t1]


def imu_check(rows, t_stop, t_next):
    kin = gt_kin(gt_series(rows))
    pre = [x for x in kin if t_stop - 0.6 <= x[0] <= t_stop - 0.05]
    post = [x for x in kin if t_stop - 0.05 <= x[0] <= min(t_next, t_stop + 2.0)]
    if len(pre) < 5 or len(post) < 5:
        return None
    sp = lambda x: math.hypot(x[1][0], x[1][1])  # noqa: E731
    v0 = mean(sp(x) for x in pre)
    if v0 < 0.1:
        return None
    t90 = next((x[0] for x in post if sp(x) < 0.9 * v0), None)
    t10 = next((x[0] for x in post if sp(x) < 0.1 * v0), None)
    if t90 is None or t10 is None or t10 - t90 < 0.05:
        return None
    win = [x for x in kin if t90 <= x[0] <= t10]

    def f_pred(x):            # GT specific force in base_link
        q = x[3]
        return TP.qrot(qinv(q), (x[2][0], x[2][1], x[2][2] + G))
    fp_pre = [mean(f_pred(x)[c] for x in pre) for c in range(3)]
    fp_win = [mean(f_pred(x)[c] for x in win) for c in range(3)]
    dgt = [fp_win[c] - fp_pre[c] for c in range(3)]
    ngt = math.sqrt(sum(c * c for c in dgt))
    a_gt_h = mean(-(x[2][0] * x[1][0] + x[2][1] * x[1][1]) / max(sp(x), 1e-3) for x in win)   # decel along travel
    pitch = mean(math.degrees(math.asin(max(-1, min(1, 2 * (x[3][3] * x[3][1] - x[3][2] * x[3][0]))))) for x in win)
    pitch0 = mean(math.degrees(math.asin(max(-1, min(1, 2 * (x[3][3] * x[3][1] - x[3][2] * x[3][0]))))) for x in pre)
    res = dict(t_stop=round(t_stop, 2), v0=round(v0, 3), t90=round(t90 - t_stop, 3), t10=round(t10 - t_stop, 3),
               gt_decel_world=round(a_gt_h, 3), gt_df_body=[round(c, 3) for c in dgt], gt_df_norm=round(ngt, 3),
               pitch_pre_deg=round(pitch0, 2), pitch_win_deg=round(pitch, 2), src={})
    srcs = {'imu': [(t, d['f']) for t, d in window(rows, 'imu', t_stop - 0.7, t10 + 0.1)]}
    for t, d in window(rows, 'imux', t_stop - 0.7, t10 + 0.1):
        srcs.setdefault('imu_' + d['u'], []).append((t, d['f']))
    frames = {}
    for t, d in window(rows, 'imux', t_stop - 0.7, t10 + 0.1):
        frames['imu_' + d['u']] = d.get('fr')
    for name, s in srcs.items():
        a = [f for t, f in s if t_stop - 0.6 <= t <= t_stop - 0.05]
        b = [f for t, f in s if t90 <= t <= t10]
        if len(a) < 3 or len(b) < 3:
            continue
        d = [mean(f[c] for f in b) - mean(f[c] for f in a) for c in range(3)]
        nd = math.sqrt(sum(c * c for c in d))
        proj = sum(d[c] * dgt[c] for c in range(3)) / ngt if ngt > 1e-6 else float('nan')
        pk = max(math.sqrt(sum((f[c] - mean(x[c] for x in a)) ** 2 for c in range(3))) for f in b)
        res['src'][name] = dict(frame=frames.get(name), n=len(b), df=[round(c, 3) for c in d], norm=round(nd, 3),
                                along_gt=round(proj, 3), ratio=round(proj / ngt, 3) if ngt > 1e-6 else None,
                                peak=round(pk, 3))
    # wheel deceleration x r: slope of mean |wheel joint velocity| x r
    w = []
    for t, d in window(rows, 'js', t90, t10):
        v = [abs(d['v'][d['n'].index(f'{c}_wheel_joint')]) * R for c in TP.CORNERS]
        w.append((t, mean(v)))
    if len(w) > 3:
        tm, vm = mean(x[0] for x in w), mean(x[1] for x in w)
        sl = sum((x[0] - tm) * (x[1] - vm) for x in w) / max(sum((x[0] - tm) ** 2 for x in w), 1e-9)
        res['src']['wheel_decel_x_r'] = dict(along_gt=round(-sl, 3), ratio=round(-sl / ngt, 3) if ngt else None)
    return res


def ideal(vx, vy, wz):
    out = {}
    for c, (x, y) in MOD.items():
        mx, my = vx - wz * y, vy + wz * x
        ang, sp = math.degrees(math.atan2(my, mx)), math.hypot(mx, my)
        if abs(ang) > 90.0:                       # swerve modules flip the wheel instead of steering past 90 deg
            ang -= math.copysign(180.0, ang)
            sp = -sp
        out[c] = (ang, sp)
    return out


def turn_check(rows, t0, t1, cmd):
    vx, vy, wz = cmd
    idl = ideal(vx, vy, wz)
    a, b = t0 + 1.0, t1 - 0.1                     # steady part
    js = window(rows, 'js', a, b)
    sc = window(rows, 'scmd', a, b)
    mo = window(rows, 'motor', a, b)
    res = dict(cmd=cmd, window=[round(a, 2), round(b, 2)], wheels={})
    gtw = {c: gt_series(rows, f'{c}_wheel') for c in TP.CORNERS}
    body = gt_kin(gt_series(rows))
    bw = [x for x in body if a <= x[0] <= b]
    if bw:
        vb = mean(math.hypot(x[1][0], x[1][1]) for x in bw)
        # yaw rate from quaternion differences
        yaw = [(x[0], math.atan2(2 * (x[3][3] * x[3][2] + x[3][0] * x[3][1]), 1 - 2 * (x[3][1] ** 2 + x[3][2] ** 2)))
               for x in bw]
        dy = [math.remainder(yaw[i + 1][1] - yaw[i][1], 2 * math.pi) for i in range(len(yaw) - 1)]
        wzm = sum(dy) / (yaw[-1][0] - yaw[0][0]) if len(yaw) > 2 else float('nan')
        res['body'] = dict(v=round(vb, 3), v_cmd=round(math.hypot(vx, vy), 3), wz=round(wzm, 3), wz_cmd=wz)
    spd_ideal_max = max(abs(v) for _, v in idl.values()) or 1.0
    rim_max = max((abs(mean(d['v'][d['n'].index(f'{c}_wheel_joint')] for t, d in js)) * R for c in TP.CORNERS),
                  default=0) or 1.0
    for i, c in enumerate(TP.CORNERS):
        w = {}
        w['steer_ideal_deg'] = round(idl[c][0], 1)
        w['steer_act_deg'] = round(math.degrees(mean(d['p'][d['n'].index(f'{c}_steer_joint')] for t, d in js)), 1)
        if sc:
            w['steer_cmd_deg_raw'] = round(math.degrees(mean(d[i] for t, d in sc if len(d) > i)), 1)
        rim = mean(d['v'][d['n'].index(f'{c}_wheel_joint')] for t, d in js) * R
        w['rim_v'] = round(rim, 4)
        w['speed_ratio'] = round(abs(rim) / rim_max, 3)
        w['speed_ratio_ideal'] = round(abs(idl[c][1]) / spd_ideal_max, 3)
        w['effort'] = round(mean(d['e'][d['n'].index(f'{c}_wheel_joint')] for t, d in js), 3)
        if mo:
            for key in ('req', 'cmd', 'w_meas', 'tau_load', 'tau_avail'):
                w[key] = round(mean(d[key][i] for t, d in mo), 4)
            w['limited_frac'] = round(mean(1.0 if d['limited'][i] else 0.0 for t, d in mo), 2)
        g = [x for x in gtw[c] if a - 0.1 <= x[0] <= b + 0.1]
        lat, lon = [], []
        for n in range(len(g)):
            p, q = central(g, n)
            if q == p:
                continue
            dt = g[q][0] - g[p][0]
            v = [(g[q][1][k] - g[p][1][k]) / dt for k in range(3)]
            ax = TP.qrot(tuple(g[n][1][3:7]), (0.0, 1.0, 0.0))
            nh = math.hypot(ax[0], ax[1])
            if nh < 0.3:
                continue
            lat.append(abs(v[0] * ax[0] + v[1] * ax[1]) / nh)
            lon.append((v[0] * ax[1] - v[1] * ax[0]) / nh)
        if lat:
            w['gt_lat_v_mean'] = round(mean(lat), 4)
            w['gt_lat_v_max'] = round(max(lat), 4)
            w['gt_long_v'] = round(mean(lon), 4)
        res['wheels'][c] = w
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data')
    ap.add_argument('--scenario', default='flat')
    ap.add_argument('--json')
    a = ap.parse_args()
    rows = [r for r in A.load(a.data) if r[3] == a.scenario]
    t_drive, segs = marks(rows)
    out = dict(file=a.data, scenario=a.scenario, imu=[], turns=[])
    for n in range(len(segs) - 1):
        t, v = segs[n]
        t_next = segs[n + 1][0]
        if v is None:
            continue
        nxt = segs[n + 1][1]
        if math.hypot(v[0], v[1]) > 0.1 and abs(v[2]) < 1e-6 and nxt is not None and not any(nxt):
            r = imu_check(rows, t_next, segs[n + 2][0] if n + 2 < len(segs) else t_next + 1.5)
            if r:
                r['seg_from_drive'] = round(t_next - t_drive, 2)
                out['imu'].append(r)
        if abs(v[2]) > 1e-6:
            r = turn_check(rows, t, t_next, v)
            r['seg_from_drive'] = [round(t - t_drive, 2), round(t_next - t_drive, 2)]
            out['turns'].append(r)
    s = json.dumps(out, indent=1)
    print(s)
    if a.json:
        with open(a.json, 'w') as f:
            f.write(s)


if __name__ == '__main__':
    main()
