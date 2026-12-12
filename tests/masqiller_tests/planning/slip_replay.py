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
IMU = '/imu/data_unbiased'
IX = (0, 1, 5)


def st(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def extract(tag):
    cache = os.path.join(HERE, 'logs', f'slipin_{tag}.npz')
    if os.path.exists(cache):
        D = np.load(cache)
        return {k.replace('__', '/'): D[k] for k in D.files}
    out = {k: [] for k in ODOM + LIVE + [IMU, '/sliptrace/gt']}
    for topic, m in read_bag(os.path.join(HERE, 'logs', f'slipbag_{tag}'), list(out)):
        if topic in ODOM:
            tw, p, q = m.twist.twist, m.pose.pose.position, m.pose.pose.orientation
            Ct, Cp = np.array(m.twist.covariance).reshape(6, 6), np.array(m.pose.covariance).reshape(6, 6)
            out[topic].append([st(m), tw.linear.x, tw.linear.y, tw.angular.z, *Ct[np.ix_(IX, IX)].ravel(),
                               p.x, p.y, yaw_q(q), *Cp[np.ix_(IX, IX)].ravel()])
        elif topic == IMU:
            w, a = m.angular_velocity, m.linear_acceleration
            out[topic].append([st(m), w.x, w.y, w.z, m.angular_velocity_covariance[8], a.x, a.y, a.z, 0, 0, 0, -1, 0])
        else:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            out[topic].append([st(m), p.x, p.y, yaw_q(q)])
    res = {k: np.array(v) for k, v in out.items() if v}
    np.savez(cache, **{k.replace('/', '__'): v for k, v in res.items()})
    return res


def err_vs_gt(traj, gt, t0=None):
    """traj rows [t, x, y, yaw]; returns (t, err) after aligning traj to GT at t0 (default first traj sample)."""
    t0 = traj[0, 0] if t0 is None else t0
    i = min(np.searchsorted(traj[:, 0], t0), len(traj) - 1)
    j = min(np.searchsorted(gt[:, 0], traj[i, 0]), len(gt) - 1)
    q = gt[j]
    gyaw = 2 * math.atan2(q[3], 1.0) if False else None  # unused
    return i, j


def gt_rows(G):
    return G   # [t, x, y, yaw]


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
