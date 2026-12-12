#!/usr/bin/env python3
"""Offline EKF replays on a slip trace bag (SLIP_LOCALISATION_12DEC.md). Needs ROS sourced (rosbag2_py).

  python3 -B slip_replay.py <TAG> [--validate] [--cfg name ...]

Uses loc/proposed/ekf05/ekf_offline.py (line-by-line robot_localization 2D EKF, validated to 3 mm/10 m against the
live ekf_node) on the recorded EKF inputs: /odom, /odom_slip, /visual_odom, /lidar_odom, /imu/data_unbiased,
/odom_gated. Errors are vs /sliptrace/gt after a rigid alignment at the first EKF sample (as slip_analyze.py).
--validate  also compares the replay of the configs that ran live (default -> /odometry/filtered, sh_vis, sh_fused)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'loc', 'proposed', 'ekf05'))
sys.path.insert(0, os.path.join(HERE, '..', 'loc'))
import ekf_offline as E  # noqa: E402
from replay import read_bag  # noqa: E402

ODOM = ['/odom', '/odom_slip', '/visual_odom', '/lidar_odom', '/odom_gated']
LIVE = ['/odometry/filtered', '/odometry/sh_vis', '/odometry/sh_fused']
IMU = os.environ.get('SLIP_IMU', '/imu/data_unbiased')
IMUS = ['/imu/data_unbiased', '/imu/data', '/imu/data_fused']
IX = (0, 1, 5)
WZ = os.environ.get('SLIP_WZ', '1') == '1'   # pass the reference yaw rate to on_gate_ref (new core)


def st(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def extract(tag):
    cache = os.path.join(HERE, 'logs', f'slipin_{tag}.npz')
    if os.path.exists(cache):
        D = np.load(cache)
        return {k.replace('__', '/'): D[k] for k in D.files}
    out = {k: [] for k in ODOM + LIVE + IMUS + ['/sliptrace/gt']}
    for topic, m in read_bag(os.path.join(HERE, 'logs', f'slipbag_{tag}'), list(out)):
        if topic in ODOM:
            tw, p, q = m.twist.twist, m.pose.pose.position, m.pose.pose.orientation
            Ct, Cp = np.array(m.twist.covariance).reshape(6, 6), np.array(m.pose.covariance).reshape(6, 6)
            out[topic].append([st(m), tw.linear.x, tw.linear.y, tw.angular.z, *Ct[np.ix_(IX, IX)].ravel(),
                               p.x, p.y, yaw_q(q), *Cp[np.ix_(IX, IX)].ravel()])
        elif topic in IMUS:
            w, a = m.angular_velocity, m.linear_acceleration
            out[topic].append([st(m), w.x, w.y, w.z, m.angular_velocity_covariance[8], a.x, a.y, a.z, 0, 0, 0, -1, 0])
        else:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            out[topic].append([st(m), p.x, p.y, yaw_q(q)])
    res = {k: np.array(v) for k, v in out.items() if v}
    np.savez(cache, **{k.replace('/', '__'): v for k, v in res.items()})
    return res


def joint_rows(tag):
    """[t, w FL FR RL RR, steer FL FR RL RR, width_l, width_r] from /joint_states (cached)."""
    cache = os.path.join(HERE, 'logs', f'slipjs_{tag}.npy')
    if os.path.exists(cache):
        return np.load(cache)
    names = ['front_left', 'front_right', 'rear_left', 'rear_right']
    rows = []
    for _, m in read_bag(os.path.join(HERE, 'logs', f'slipbag_{tag}'), ['/joint_states']):
        idx = {n: i for i, n in enumerate(m.name)}
        try:
            w = [m.velocity[idx[n + '_wheel_joint']] for n in names]
            th = [m.position[idx[n + '_steer_joint']] for n in names]
        except (KeyError, IndexError):
            continue
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        rows.append([st(m)] + w + th + [wl, wr])
    a = np.array(rows)
    np.save(cache, a)
    return a


def slip_core(D, js, refs=('/visual_odom',), **params):
    """run SlipOdomCore (masqiller_localization/scripts/slip_odometry.py, as the node does) on the recorded
    joint_states + /imu/data_unbiased (+ reference twists for ref_gate); returns odometry rows like extract()."""
    sys.path.insert(0, os.environ.get('SLIP_ODOM_DIR', os.path.expanduser('~/ros2_ws/src/masqiller_localization/scripts')))
    import importlib
    import slip_odometry as so
    importlib.reload(so)
    core = so.SlipOdomCore(**params)
    ev = [(r[0], 1, r) for r in D[IMU]] + [(r[0], 2, r) for r in js]
    for k in refs:
        if k in D:
            ev += [(r[0], 3, (k, r)) for r in D[k]]
    ev.sort(key=lambda e: (e[0], e[1]))
    out, gate_t = [], 0.0
    for t, kind, r in ev:
        if kind == 1:
            core.on_imu(t, (r[1], r[2], r[3]), (r[5], r[6], r[7]))
        elif kind == 3:
            k, q = r
            core.on_gate_ref(t, q[1], q[2], max(q[4], q[8]), k, **({'wz': q[3]} if 0.0 < q[12] < 1e3 and WZ else {}))
        else:
            xy = [(sx * 0.1403, sy * (0.238 + (r[9] if sy > 0 else r[10]))) for sx, sy in so.SIGNS]
            o = core.step(t, list(r[1:5]), list(r[5:9]), xy)
            if o is None:
                continue
            v = o['var']
            out.append([t, o['vx'], o['vy'], o['wz'], v[0], 0, 0, 0, v[1], 0, 0, 0, v[2],
                        o['x'], o['y'], o['yaw'], o['var_xy'], 0, 0, 0, o['var_xy'], 0, 0, 0, o['var_yaw']])
            gate_t += 0.01 if o.get('gate') else 0.0
    return np.array(out), dict(gate_s=round(gate_t, 1), events=core.gate_events)


def score(traj, gt, t0):
    i = min(np.searchsorted(traj[:, 0], t0), len(traj) - 1)
    j = min(np.searchsorted(gt[:, 0], traj[i, 0]), len(gt) - 1)
    dyaw = gt[j, 3] - traj[i, 3]
    c, s = math.cos(dyaw), math.sin(dyaw)
    dx, dy = traj[:, 1] - traj[i, 1], traj[:, 2] - traj[i, 2]
    wx, wy = gt[j, 1] + c * dx - s * dy, gt[j, 2] + s * dx + c * dy
    jj = np.clip(np.searchsorted(gt[:, 0], traj[:, 0]), 0, len(gt) - 1)
    e = np.hypot(wx - gt[jj, 1], wy - gt[jj, 2])
    sel = traj[:, 0] >= t0
    return float(e[sel][-1]), float(e[sel].max()), e, sel


def cfgs():
    s = E.src
    imu = dict(topic=IMU, bias_sub=0.0, var_scale=1.0)
    lo_pose = s('/lidar_odom', twist=('vx', 'vy'), pose=('x', 'y', 'yaw'), twist_thr=4.0, pose_thr=5.0)
    return {
        'default': dict(odom=[s('/odom')], imu=imu),
        'sh_vis': dict(odom=[s('/odom_slip', twist_thr=6.0), s('/visual_odom', twist_thr=4.0)], imu=imu),
        'sh_fused': dict(odom=[s('/odom_slip', twist_thr=6.0), lo_pose, s('/visual_odom', twist_thr=4.0)], imu=imu),
        'odom_vis': dict(odom=[s('/odom'), s('/visual_odom', twist_thr=4.0)], imu=imu),
        'gated': dict(odom=[s('/odom_gated')], imu=imu),
        'gated_vis': dict(odom=[s('/odom_gated'), s('/visual_odom', twist_thr=4.0)], imu=imu),
        'gated_fused': dict(odom=[s('/odom_gated'), lo_pose, s('/visual_odom', twist_thr=4.0)], imu=imu),
    }


def main():
    tag = sys.argv[1]
    D = extract(tag)
    gt = D['/sliptrace/gt']
    want = [a for a in sys.argv[2:] if not a.startswith('--')] or list(cfgs())
    t0 = D['/odometry/filtered'][0, 0] if '/odometry/filtered' in D else gt[0, 0]
    t0 = max(t0, D['/visual_odom'][0, 0] if '/visual_odom' in D else t0)
    print(f'{tag}: t0 {t0:.1f}, GT to {gt[-1, 0]:.1f}; inputs ' + ', '.join(f'{k} {len(v)}' for k, v in D.items()))
    if '--validate' in sys.argv:
        for k in LIVE:
            if k in D:
                fe, me, *_ = score(D[k], gt, t0)
                print(f'  LIVE {k:22s} final {fe:6.3f}  max {me:6.3f}')
    gate_cfgs = [a.split('=', 1)[1] for a in sys.argv if a.startswith('--gate=')]
    if '--gate' in sys.argv or gate_cfgs:
        js = joint_rows(tag)
        base, _ = slip_core(D, js)
        fe, me, *_ = score(np.column_stack([base[:, 0], base[:, 13:16]]), gt, t0)
        rec = D['/odom_slip']
        dv = np.interp(rec[:, 0], base[:, 0], base[:, 1]) - rec[:, 1]
        print(f'  slip core replay (gate off) vs recorded /odom_slip: |dvx| p99 {np.percentile(np.abs(dv), 99):.4f}')
        prm = dict(ref_gate=True)
        for kv in (gate_cfgs[0].split(',') if gate_cfgs else []):
            k, v = kv.split(':')
            prm[k] = float(v)
        D['/odom_gated'], gi = slip_core(D, js, **prm)
        print(f'  gated slip odometry {prm}: gate active {gi["gate_s"]} s, {gi["events"]} events')
    for name in want:
        c = cfgs()[name]
        if any(s['topic'] not in D for s in c['odom']):
            print(f'  {name:12s} (missing input)')
            continue
        traj, info = E.run(D, c)
        fe, me, *_ = score(traj, gt, t0)
        print(f'  {name:12s} final {fe:6.3f}  max {me:6.3f}  rejected {info["rejected"]}  n {info["n"]}')


if __name__ == '__main__':
    main()
