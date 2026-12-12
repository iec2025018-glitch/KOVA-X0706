#!/usr/bin/env python3
"""Analyse a slip trace bag (slip_trace.py): python3 -B slip_analyze.py <TAG> [--win 5] [--npz]

Reads logs/slipbag_<TAG> (needs ROS sourced). All estimates are compared with ground truth (/sliptrace/gt) after a
2D rigid alignment at the first common sample (same anchoring idea as nav_test.py: estimate frame <-> world at the
start). Prints per-window rows:
  t, GT speed (planar), wheel-odom speed |v| (/odom), /odom sigma_vx, fit rms (recomputed), wheel speeds (r*w),
  steer angles, cmd_vel (driver input), EKF error, shadow errors, VO / LO accept fraction, GT pitch, slip ratio
and a summary: distance by GT vs integrated per source, final error per estimator.
--npz writes logs/slipan_<TAG>.npz with the aligned series (for plots / offline EKF replays).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'loc'))
from replay import read_bag  # noqa: E402

R_W = 0.040
NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
EST = ['/odometry/filtered', '/odometry/sh_vis', '/odometry/sh_fused', '/odom', '/odom_slip', '/visual_odom',
       '/lidar_odom', '/odometry/slip_gate', '/odom_gated']


def st(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load(tag):
    path = os.path.join(HERE, 'logs', f'slipbag_{tag}')
    D = {k: [] for k in ['gt', 'js', 'cmd', 'cmd_safe', 'imu', 'odomcov', 'voinfo', 'loinfo', 'slipinfo', 'gateinfo']
         + EST}
    topics = ['/sliptrace/gt', '/joint_states', '/cmd_vel', '/cmd_vel_safe', '/imu/data_unbiased', '/visual_odom/info',
              '/lidar_odom/info', '/odom_slip/info', '/odom_gated/info'] + EST
    for topic, m in read_bag(path, topics):
        if topic == '/sliptrace/gt':
            q = m.pose.pose.orientation
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            p = m.pose.pose.position
            D['gt'].append([st(m), p.x, p.y, p.z, roll, pitch, yaw_q(q)])
        elif topic == '/joint_states':
            idx = {n: i for i, n in enumerate(m.name)}
            try:
                w = [m.velocity[idx[n + '_wheel_joint']] for n in NAMES]
                s = [m.position[idx[n + '_steer_joint']] for n in NAMES]
            except (KeyError, IndexError):
                continue
            e = [m.effort[idx[n + '_wheel_joint']] if len(m.effort) > idx[n + '_wheel_joint'] else float('nan')
                 for n in NAMES]
            wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
            wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
            D['js'].append([st(m)] + w + s + e + [wl, wr])
        elif topic in ('/cmd_vel', '/cmd_vel_safe'):
            k = 'cmd' if topic == '/cmd_vel' else 'cmd_safe'
            D[k].append([D['js'][-1][0] if D['js'] else 0.0, m.linear.x, m.linear.y, m.angular.z])
        elif topic == '/imu/data_unbiased':
            a, w = m.linear_acceleration, m.angular_velocity
            D['imu'].append([st(m), w.z, a.x, a.y, a.z])
        elif topic.endswith('/info'):
            k = {'/visual_odom/info': 'voinfo', '/lidar_odom/info': 'loinfo', '/odom_slip/info': 'slipinfo',
                 '/odom_gated/info': 'gateinfo'}[topic]
            try:
                d = json.loads(m.data)
            except ValueError:
                continue
            D[k].append([D['js'][-1][0] if D['js'] else 0.0, d])
        else:
            p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            c = m.twist.covariance
            D[topic].append([st(m), p.x, p.y, yaw_q(q), tw.linear.x, tw.linear.y, tw.angular.z, c[0], c[7], c[35]])
    out = {}
    for k, v in D.items():
        out[k] = v if k.endswith('info') else (np.array(v) if v else np.zeros((0, 10)))
    return out


def align(est, gt, t0):
    """rigid 2D transform estimate -> world from the samples nearest t0; returns world xy of est."""
    i, j = np.searchsorted(est[:, 0], t0), np.searchsorted(gt[:, 0], t0)
    i, j = min(i, len(est) - 1), min(j, len(gt) - 1)
    dyaw = gt[j, 6] - est[i, 3]
    c, s = math.cos(dyaw), math.sin(dyaw)
    dx, dy = est[:, 1] - est[i, 1], est[:, 2] - est[i, 2]
    return np.column_stack([est[:, 0], gt[j, 1] + c * dx - s * dy, gt[j, 2] + s * dx + c * dy])


def interp(ts, t, v):
    return np.interp(ts, t, v)


def fit_rms(js):
    """least-squares residual of the 8 module equations (as swerve_odometry.py), per joint_states row."""
    out = []
    for row in js:
        w, s = row[1:5], row[5:9]
        wl, wr = row[13], row[14]
        A, b = [], []
        for i, (sx, sy) in enumerate(SIGNS):
            xi, yi = sx * 0.1403, sy * (0.238 + (wl if sy > 0 else wr))
            v = w[i] * R_W
            A += [[1.0, 0.0, -yi], [0.0, 1.0, xi]]
            b += [v * math.cos(s[i]), v * math.sin(s[i])]
        A, b = np.array(A), np.array(b)
        sol, res, *_ = np.linalg.lstsq(A, b, rcond=None)
        out.append(math.sqrt(float(res[0]) / 8) if len(res) else 0.0)
    return np.array(out)


def main():
    tag = sys.argv[1]
    win = float(sys.argv[sys.argv.index('--win') + 1]) if '--win' in sys.argv else 5.0
    D = load(tag)
    gt = D['gt']
    if len(gt) < 10:
        print('no GT'); return
    t0 = max(gt[0, 0], D['/odometry/filtered'][0, 0] if len(D['/odometry/filtered']) else gt[0, 0])
    # GT planar velocity in the world, then body frame
    tg = gt[:, 0]
    vxw, vyw = np.gradient(gt[:, 1], tg), np.gradient(gt[:, 2], tg)
    W = {}
    for k in EST:
        if len(D[k]) > 5 and k not in ('/visual_odom',):
            W[k] = align(D[k], gt, t0)
    js = D['js']
    rms = fit_rms(js) if len(js) else np.zeros(0)
    print(f'TAG {tag}: gt {len(gt)}  js {len(js)}  ' + '  '.join(f'{k} {len(D[k])}' for k in EST))
    hdr = ('t', 'gt_v', 'odom_v', 'sig_vx', 'rms', 'wheel_v(FL FR RL RR)', 'steer_deg', 'cmd(vx vy wz)', 'pitch',
           'ekf_err', 'shvis_err', 'shfus_err', 'vo_ok', 'lo_ok')
    print(' | '.join(hdr))
    tend = gt[-1, 0]
    t = t0
    odom = D['/odom']
    while t < tend:
        t1 = t + win
        g = (tg >= t) & (tg < t1)
        if g.sum() < 2:
            t = t1; continue
        gv = float(np.mean(np.hypot(vxw[g], vyw[g])))
        o = (odom[:, 0] >= t) & (odom[:, 0] < t1) if len(odom) else np.zeros(0, bool)
        ov = float(np.mean(np.hypot(odom[o, 4], odom[o, 5]))) if o.any() else float('nan')
        sig = float(np.sqrt(np.mean(odom[o, 7]))) if o.any() else float('nan')
        j = (js[:, 0] >= t) & (js[:, 0] < t1) if len(js) else np.zeros(0, bool)
        wv = np.mean(np.abs(js[j, 1:5]) * R_W, axis=0) if j.any() else [float('nan')] * 4
        sd = np.degrees(np.mean(js[j, 5:9], axis=0)) if j.any() else [float('nan')] * 4
        rr = float(np.mean(rms[j])) if j.any() else float('nan')
        c = D['cmd_safe'] if len(D['cmd_safe']) else D['cmd']
        cc = (c[:, 0] >= t) & (c[:, 0] < t1) if len(c) else np.zeros(0, bool)
        cm = np.mean(c[cc, 1:4], axis=0) if cc.any() else [float('nan')] * 3
        pitch = float(np.degrees(np.mean(gt[g, 5])))
        errs = []
        for k in ('/odometry/filtered', '/odometry/sh_vis', '/odometry/sh_fused'):
            if k in W:
                e = W[k]
                ii = min(np.searchsorted(e[:, 0], t1), len(e) - 1)
                jj = min(np.searchsorted(tg, e[ii, 0]), len(tg) - 1)
                errs.append(f'{math.hypot(e[ii, 1] - gt[jj, 1], e[ii, 2] - gt[jj, 2]):.2f}')
            else:
                errs.append('-')
        vo = [d for tt, d in D['voinfo'] if t <= tt < t1]
        lo = [d for tt, d in D['loinfo'] if t <= tt < t1]
        vo_ok = (sum(1 for d in vo if d.get('ok')) / len(vo)) if vo else float('nan')
        lo_ok = (sum(1 for d in lo if d.get('ok')) / len(lo)) if lo else float('nan')
        print(f'{t - t0:6.1f} | {gv:.3f} | {ov:.3f} | {sig:.3f} | {rr:.3f} | ' + ' '.join(f'{x:.2f}' for x in wv)
              + ' | ' + ' '.join(f'{x:5.0f}' for x in sd) + ' | ' + ' '.join(f'{x:+.2f}' for x in cm)
              + f' | {pitch:+.1f} | ' + ' | '.join(errs) + f' | {vo_ok:.2f} | {lo_ok:.2f}')
        t = t1
    # summary
    gd = float(np.sum(np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2]))))
    print(f'SUMMARY GT path {gd:.2f} m over {tend - t0:.0f} s')
    for k, e in W.items():
        jj = np.clip(np.searchsorted(tg, e[:, 0]), 0, len(tg) - 1)
        err = np.hypot(e[:, 1] - gt[jj, 1], e[:, 2] - gt[jj, 2])
        d = float(np.sum(np.hypot(np.diff(e[:, 1]), np.diff(e[:, 2]))))
        print(f'  {k:22s} path {d:7.2f} m  final err {err[-1]:6.3f}  max err {err.max():6.3f}  n {len(e)}')
    if D['voinfo']:
        keys = {}
        for _, d in D['voinfo']:
            r = 'ok' if d.get('ok') else str(d.get('why'))
            keys[r] = keys.get(r, 0) + 1
        print('  VO info:', keys, 'example', json.dumps(D['voinfo'][len(D['voinfo']) // 2][1])[:300])
    if D['loinfo']:
        keys = {}
        for _, d in D['loinfo']:
            r = 'ok' if d.get('ok') else str(d.get('why'))
            keys[str(r)] = keys.get(str(r), 0) + 1
        print('  LO info:', keys, 'example', json.dumps(D['loinfo'][len(D['loinfo']) // 2][1])[:300])
    if '--npz' in sys.argv:
        np.savez(os.path.join(HERE, 'logs', f'slipan_{tag}.npz'), rms=rms,
                 **{k.strip('/').replace('/', '_'): v for k, v in D.items() if not k.endswith('info')})


if __name__ == '__main__':
    main()
