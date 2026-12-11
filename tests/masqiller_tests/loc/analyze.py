#!/usr/bin/env python3
"""Analyse loc_run.py logs: python3 analyze.py data/<TAG>.jsonl [--json out.json] [--calib] [--slope-deg 4.0]

Per pattern (and per segment) and per estimate:
  dist      ground-truth path length (horizontal), m
  end_m     position error at the end, both trajectories expressed relative to their pose at the pattern start
  drift10   relative pose error over 10 m windows (KITTI-style: every 0.5 m of path, the error of the estimated
            10 m displacement), mean and max, in m per 10 m. Patterns shorter than 10 m: end error scaled to 10 m (*)
  yaw10     heading error over the same windows (deg, mean |.| and max)
  yaw_end   heading error at the end (deg); yaw_max: max |heading error| along the pattern
  cover     fraction of the pattern time the source published (lidar/visual odometry)
--calib: covariance consistency of each source's twist over 5 s windows (dead-reckoned displacement error vs the
  integrated published covariance): NEES_xy (ideal 2), NEES_yaw (ideal 1) and the cov scale that would make them
  ideal.
"""
import bisect
import json
import math
import sys
from collections import defaultdict

import numpy as np

NAMES = {'/odometry/filtered': 'default EKF', '/odometry/e_odom_fimu': 'odom+3IMU', '/odometry/e_slip': 'slip+3IMU',
         '/odometry/e_slip_lidar': 'slip+LO', '/odometry/e_slip_vis': 'slip+VO', '/odometry/fused': 'FUSED',
         '/odom': 'wheel odom', '/odom_slip': 'slip odom', '/lidar_odom': 'LO alone', '/visual_odom': 'VO alone'}
ORDER = list(NAMES)
DECIM = {'/odom': 10, '/odom_slip': 10, '/lidar_odom': 1, '/visual_odom': 1}
RATE = {'/odom': 100.0, '/odom_slip': 100.0}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(path):
    gt, pose, tw, info, pats, segs, ws = [], defaultdict(list), defaultdict(list), defaultdict(list), [], [], []
    for line in open(path):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        k = r[0]
        if k == 'gt':
            gt.append(r[1:])
        elif k == 'pose':
            pose[r[1]].append(r[2:])
        elif k == 'tw':
            tw[r[1]].append(r[2:])
        elif k == 'info':
            try:
                info[r[1]].append(json.loads(r[2]))
            except ValueError:
                pass
        elif k == 'pat':
            pats.append(r[1:])
        elif k == 'seg':
            segs.append(r[1:])
        elif k == 'ws':
            ws.append(r[1:])
        elif k == 'att':
            ATTD.setdefault(r[1], []).append(r[2:])
    gt = np.array(sorted(gt))
    pose = {k: np.array(sorted(v)) for k, v in pose.items()}
    tw = {k: np.array(sorted(v)) for k, v in tw.items()}
    return gt, pose, tw, info, pats, segs, ws


ATTD = {}
SLOPE_DEG = 4.0     # tilt above this = 'slope' (attitude split, zint). 4 deg ramp: 4.0; 2.5 deg ramp: --slope-deg 1.5


def attitude(gt, t0, t1, slope_deg=4.0):
    """roll/pitch error of each attitude source vs ground truth, split into static/moving x flat/slope.
    The 2D EKFs (default and fused) publish roll = pitch = 0: their error is the tilt itself (row 'EKF (2D)')."""
    g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
    if len(g) < 20:
        return {}
    v = np.hypot(np.gradient(g[:, 1], g[:, 0]), np.gradient(g[:, 2], g[:, 0]))
    v = np.convolve(v, np.ones(15) / 15, mode='same')
    tilt = np.degrees(np.hypot(g[:, 4], g[:, 5]))
    cls = np.where(tilt > slope_deg, 'slope', 'flat')
    wz = np.convolve(np.abs(np.gradient(np.unwrap(g[:, 6]), g[:, 0])), np.ones(15) / 15, mode='same')
    mov = np.where(wz > 0.15, 'turning', np.where(v > 0.02, 'moving', 'static'))
    out = {}
    srcs = dict(ATTD)
    srcs['EKF (2D)'] = [[t, 0.0, 0.0] for t in g[::5, 0]]
    for topic, rows in srcs.items():
        A = np.array(rows)
        A = A[(A[:, 0] >= t0) & (A[:, 0] <= t1)]
        if len(A) < 5:
            continue
        gr = np.interp(A[:, 0], g[:, 0], g[:, 4])
        gp = np.interp(A[:, 0], g[:, 0], g[:, 5])
        c = np.array([cls[min(np.searchsorted(g[:, 0], t), len(g) - 1)] + '_' + mov[min(np.searchsorted(g[:, 0], t), len(g) - 1)]
                      for t in A[:, 0]])
        er, ep = np.degrees(A[:, 1] - gr), np.degrees(A[:, 2] - gp)
        d = {}
        for k in sorted(set(c)):
            m = c == k
            d[k] = dict(n=int(m.sum()), roll_mean=round(float(er[m].mean()), 3), roll_rms=round(float(np.sqrt((er[m] ** 2).mean())), 3),
                        pitch_mean=round(float(ep[m].mean()), 3), pitch_rms=round(float(np.sqrt((ep[m] ** 2).mean())), 3),
                        pitch_maxabs=round(float(np.abs(ep[m]).max()), 3),
                        gt_pitch_mean=round(float(np.degrees(gp[m]).mean()), 2))
        out[topic] = d
    return out


def zint(gt, t0, t1, slope_deg=4.0):
    """base z integrated from the body-axis speed and the BODY pitch (what a 2D EKF + IMU-pitch z integrator
    does) vs ground-truth z, and the same with the PATH slope (direction of the ground-truth velocity)."""
    g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
    if len(g) < 20:
        return {}
    t = g[:, 0]
    vel = np.column_stack([np.gradient(g[:, k], t) for k in (1, 2, 3)])
    p, y = g[:, 5], g[:, 6]
    xax = np.column_stack([np.cos(p) * np.cos(y), np.cos(p) * np.sin(y), -np.sin(p)])
    vb = (vel * xax).sum(1)                              # speed along the body x axis
    dt = np.diff(t, prepend=t[0])
    z_body = np.cumsum(vb * -np.sin(p) * dt)
    z_gt = g[:, 3] - g[0, 3]
    i = int(np.argmax(np.abs(z_gt)))
    return dict(z_gt_max=round(float(z_gt[i]), 4), z_bodypitch_at_max=round(float(z_body[i]), 4),
                z_err_at_max_mm=round(1000 * float(z_body[i] - z_gt[i]), 1), z_err_end_mm=round(1000 * float(z_body[-1] - z_gt[-1]), 1),
                body_pitch_on_slope_deg=round(float(np.degrees(np.median(p[np.abs(np.degrees(p)) > slope_deg]))) if (np.abs(np.degrees(p)) > slope_deg).any() else 0.0, 2),
                path_slope_on_slope_deg=round(float(np.degrees(np.median(np.arctan2(vel[:, 2], np.hypot(vel[:, 0], vel[:, 1]))[
                    (np.abs(np.degrees(p)) > slope_deg) & (np.hypot(vel[:, 0], vel[:, 1]) > 0.05)]))) if ((np.abs(np.degrees(p)) > slope_deg) & (np.hypot(vel[:, 0], vel[:, 1]) > 0.05)).any() else 0.0, 2))


def windows(pats, segs):
    """[(name, t0, t1)] for every pattern and segment."""
    out = []
    st = {}
    for name, ev, t, *rest in pats:
        if ev == 'start':
            st[name] = t
        elif name in st:
            out.append((name, st.pop(name), t))
    sst = {}
    for name, ev, t, *rest in segs:
        if ev == 'start':
            sst[name] = (t, rest[0] if rest else '')
        elif name in sst:
            t0, scen = sst.pop(name)
            out.append((f'SEG:{name}', t0, t))
    return out


def interp_gt(gt, t):
    x = np.interp(t, gt[:, 0], gt[:, 1])
    y = np.interp(t, gt[:, 0], gt[:, 2])
    yaw = np.unwrap(gt[:, 6])
    yy = wrap(np.interp(t, gt[:, 0], yaw))
    return np.column_stack([x, y, yy])


def rel(P, P0):
    """poses P (N,3) relative to P0 (3,)."""
    c, s = math.cos(P0[2]), math.sin(P0[2])
    dx, dy = P[:, 0] - P0[0], P[:, 1] - P0[1]
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy, wrap(P[:, 2] - P0[2])])


def metrics(gt, est, t0, t1, win=10.0):
    sel = (est[:, 0] >= t0) & (est[:, 0] <= t1)
    E = est[sel]
    if len(E) < 5:
        return None
    G = interp_gt(gt, E[:, 0])
    Er, Gr = rel(E[:, 1:4], E[0, 1:4]), rel(G, G[0])
    err = np.hypot(Er[:, 0] - Gr[:, 0], Er[:, 1] - Gr[:, 1])
    yerr = np.degrees(wrap(Er[:, 2] - Gr[:, 2]))
    # GT path length from the dense GT stream
    gsel = (gt[:, 0] >= E[0, 0]) & (gt[:, 0] <= E[-1, 0])
    gg = gt[gsel]
    seg = np.hypot(np.diff(gg[:, 1]), np.diff(gg[:, 2]))
    dist = float(seg.sum())
    # path length at the estimate stamps
    cum = np.interp(E[:, 0], gg[1:, 0], np.cumsum(seg)) if len(gg) > 1 else np.zeros(len(E))
    rpe_t, rpe_y = [], []
    if dist >= win:
        s = 0.0
        while s + win <= dist:
            i = int(np.searchsorted(cum, s))
            j = int(np.searchsorted(cum, s + win))
            if j >= len(E):
                break
            dE = rel(E[j:j + 1, 1:4], E[i, 1:4])[0]
            dG = rel(G[j:j + 1], G[i])[0]
            rpe_t.append(math.hypot(dE[0] - dG[0], dE[1] - dG[1]))
            rpe_y.append(abs(math.degrees(wrap(dE[2] - dG[2]))))
            s += 0.5
    scaled = False
    if not rpe_t:
        scaled = True
        rpe_t = [err[-1] * win / max(dist, 1e-3)]
        rpe_y = [abs(yerr[-1])]
    return dict(dist=round(dist, 2), end_m=round(float(err[-1]), 3), max_m=round(float(err.max()), 3),
                drift10=round(float(np.mean(rpe_t)), 3), drift10_max=round(float(np.max(rpe_t)), 3),
                yaw10=round(float(np.mean(rpe_y)), 2), yaw10_max=round(float(np.max(rpe_y)), 2),
                yaw_end=round(float(yerr[-1]), 2), yaw_max=round(float(np.abs(yerr).max()), 2), scaled=scaled,
                t_span=round(float(E[-1, 0] - E[0, 0]), 1), samples=int(len(E)))


def coverage(info, topic, t0, t1):
    rows = [d for d in info.get(topic + '/info', []) if t0 <= d.get('t', -1) <= t1]
    if not rows:
        return None, {}
    ok = sum(1 for d in rows if d.get('ok'))
    why = defaultdict(int)
    for d in rows:
        if not d.get('ok'):
            why[d.get('why', '?')] += 1
    return round(ok / len(rows), 3), dict(why)


def calib(gt, tw, t0, t1, H=5.0):
    """NEES of each source's dead-reckoned displacement over H-second windows."""
    out = {}
    for topic, T in tw.items():
        T = T[(T[:, 0] >= t0) & (T[:, 0] <= t1)]
        if len(T) < 10:
            continue
        D = DECIM.get(topic, 1)
        G = interp_gt(gt, T[:, 0])
        dts = np.diff(T[:, 0])
        good_dt = dts < 0.6
        nees_xy, nees_yaw, n = [], [], 0
        i = 0
        while i < len(T) - 2:
            j = i + 1
            x = y = yaw = 0.0
            Cxy = np.zeros((2, 2))
            vyaw = 0.0
            valid = True
            while j < len(T) and T[j, 0] - T[i, 0] < H:
                dt = T[j, 0] - T[j - 1, 0]
                if not good_dt[j - 1]:
                    valid = False
                    break
                vx, vy, wz, cxx, cyy, czz, cxy = T[j, 1:8]
                c, s = math.cos(yaw + 0.5 * wz * dt), math.sin(yaw + 0.5 * wz * dt)
                x += (c * vx - s * vy) * dt
                y += (s * vx + c * vy) * dt
                yaw += wz * dt
                R = np.array([[c, -s], [s, c]])
                Cv = np.array([[cxx, cxy], [cxy, cyy]])
                f = dt * dt / D if D > 1 else dt * dt
                Cxy += R @ Cv @ R.T * f
                vyaw += min(czz, 1e3) * f
                j += 1
            if not valid or j >= len(T):
                i = j
                continue
            dG = rel(G[j - 1:j], G[i])[0]
            e = np.array([x - dG[0], y - dG[1]])
            try:
                nees_xy.append(float(e @ np.linalg.solve(Cxy + np.eye(2) * 1e-12, e)))
            except np.linalg.LinAlgError:
                pass
            nees_yaw.append(float(wrap(yaw - dG[2]) ** 2 / max(vyaw, 1e-12)))
            n += 1
            i = j
        if n:
            mx, my = float(np.median(nees_xy)), float(np.median(nees_yaw))
            out[topic] = dict(windows=n, nees_xy_median=round(mx, 3), nees_xy_mean=round(float(np.mean(nees_xy)), 3),
                              nees_yaw_median=round(my, 3),
                              scale_xy=round(float(np.mean(nees_xy)) / 2.0, 3),
                              scale_yaw=round(float(np.mean(nees_yaw)), 3))
    return out


def main():
    global SLOPE_DEG
    path = sys.argv[1]
    if '--slope-deg' in sys.argv:
        SLOPE_DEG = float(sys.argv[sys.argv.index('--slope-deg') + 1])
    gt, pose, tw, info, pats, segs, ws = load(path)
    res = {}
    wins = windows(pats, segs)
    if not wins and len(gt):
        wins = [('ALL', float(gt[0, 0]), float(gt[-1, 0]))]   # attitude-only logs (att_log.py)
    for name, t0, t1 in wins:
        row = {}
        for topic in ORDER:
            if topic not in pose:
                continue
            m = metrics(gt, pose[topic], t0, t1)
            if m is None:
                continue
            if topic in ('/lidar_odom', '/visual_odom'):
                m['cover'], m['rejected'] = coverage(info, topic, t0, t1)
            row[NAMES[topic]] = m
        # slip statistics in the window
        slips = [abs(s) for t, w in ws if t0 <= t <= t1 for _, s in w]
        states = defaultdict(int)
        for t, w in ws:
            if t0 <= t <= t1:
                for st, _ in w:
                    states[st] += 1
        row['_slip'] = dict(mean_abs=round(float(np.mean(slips)), 3) if slips else None,
                            p90=round(float(np.percentile(slips, 90)), 3) if slips else None, states=dict(states))
        if '--calib' in sys.argv:
            row['_calib'] = calib(gt, tw, t0, t1)
        if ATTD:
            row['_attitude'] = attitude(gt, t0, t1, SLOPE_DEG)
            row['_zint'] = zint(gt, t0, t1, SLOPE_DEG)
        res[name] = row
    # print
    for name, row in res.items():
        any_m = next((v for k, v in row.items() if not k.startswith('_')), None)
        if any_m is None and not row.get('_attitude'):
            continue
        print(f"\n=== {name}  dist {any_m['dist'] if any_m else '?'} m   slip {row['_slip']}")
        print(f"{'estimate':14s} {'end_m':>7s} {'max_m':>7s} {'drift10':>8s} {'d10max':>7s} {'yaw10':>6s} "
              f"{'yawend':>7s} {'yawmax':>7s} cover")
        for k, m in row.items():
            if k.startswith('_'):
                continue
            print(f"{k:14s} {m['end_m']:7.3f} {m['max_m']:7.3f} {m['drift10']:8.3f}{'*' if m['scaled'] else ' '}"
                  f"{m['drift10_max']:7.3f} {m['yaw10']:6.2f} {m['yaw_end']:7.2f} {m['yaw_max']:7.2f} "
                  f"{m.get('cover', '')} {m.get('rejected', '') or ''}")
        if row.get('_attitude'):
            print('  attitude error vs GT (deg):')
            for k, d in row['_attitude'].items():
                for c, e in d.items():
                    print(f"    {k:22s} {c:14s} n={e['n']:5d} pitch mean {e['pitch_mean']:7.3f} rms {e['pitch_rms']:6.3f} "
                          f"max {e['pitch_maxabs']:6.3f} | roll mean {e['roll_mean']:7.3f} rms {e['roll_rms']:6.3f} (gt pitch {e['gt_pitch_mean']})")
            print(f"  z integration with body pitch: {row['_zint']}")
        if '_calib' in row:
            for k, c in row['_calib'].items():
                print(f'  calib {k}: {c}')
    if '--json' in sys.argv:
        json.dump(res, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1)


if __name__ == '__main__':
    main()
