#!/usr/bin/env python3
"""Offline replay of the odometry cores on a recorded run (single thread; run under `taskset -c N` for the
one-core benchmark):

  python3 replay.py <TAG> [lo|vo|slip ...] [--param k=v ...]

Reads data/<TAG>_bag (mcap: /scan, /joint_states, /imu/data_fused, /terrain/wheel_states, /motor_model/state) and
data/<TAG>_frames (gray + depth PNGs at 10 Hz), runs LidarOdomCore / VisualOdomCore / SlipOdomCore exactly as the
nodes do, and reports per-call CPU time (mean, p95, max) plus dead-reckoning drift against ground truth from
data/<TAG>.jsonl (end error and 10 m relative error, NEES over 5 s windows).
"""
import glob
import json
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_localization/scripts'))
sys.path.insert(0, HERE)
import analyze  # noqa: E402
from lidar_odometry import LidarOdomCore  # noqa: E402
from slip_odometry import SIGNS, SlipOdomCore  # noqa: E402
from visual_odometry import VisualOdomCore, quat_to_R, tf_mat  # noqa: E402

cv2.setNumThreads(1)


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic]))


def st(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def stats(ms):
    a = np.array(ms)
    return dict(n=len(a), mean=round(float(a.mean()), 2), p95=round(float(np.percentile(a, 95)), 2),
                max=round(float(a.max()), 2)) if len(a) else {}


def drift(gt, traj, t0=None, t1=None):
    """traj: list of (t, x, y, yaw); metrics vs GT over the whole recording (or window)."""
    E = np.array(traj)
    t0 = E[0, 0] if t0 is None else t0
    t1 = E[-1, 0] if t1 is None else t1
    return analyze.metrics(gt, E, t0, t1)


def integ(traj, t, v, last):
    if last is None:
        return [t, 0.0, 0.0, 0.0]
    dt = t - last[0]
    x, y, yaw = last[1:]
    c, s = math.cos(yaw + 0.5 * v[2] * dt), math.sin(yaw + 0.5 * v[2] * dt)
    return [t, x + (c * v[0] - s * v[1]) * dt, y + (s * v[0] + c * v[1]) * dt, yaw + v[2] * dt]


def run_lo(tag, gt, params):
    core = LidarOdomCore(**params)
    bag = os.path.join(HERE, 'data', f'{tag}_bag')
    twist, gyro = None, []
    ms, traj, last, out_ok = [], [], None, 0
    calib = []
    for topic, m in read_bag(bag, ['/scan', '/odom_slip', '/imu/data_fused', '/tf_static']):
        if topic == '/tf_static':
            for tr in m.transforms:
                if tr.child_frame_id == 'laser_link':
                    core.lx, core.ly = tr.transform.translation.x, tr.transform.translation.y
            continue
        if topic == '/odom_slip':
            twist = (st(m), m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z)
            continue
        if topic == '/imu/data_fused':
            gyro.append((st(m), m.angular_velocity.z))
            gyro = gyro[-400:]
            continue
        t = st(m)
        tw = pred = None
        if twist is not None and abs(t - twist[0]) < 0.5:
            tw = (twist[1], twist[2], twist[3])
            if core.t_prev is not None:
                dt = t - core.t_prev
                g = [w for (tg, w) in gyro if core.t_prev <= tg <= t]
                wz = sum(g) / len(g) if g else tw[2]
                pred = (tw[0] * dt, tw[1] * dt, wz * dt)
        c0 = time.thread_time()
        out = core.process(t, m.ranges, m.angle_min, m.angle_increment, m.time_increment, tw, pred)
        ms.append((time.thread_time() - c0) * 1e3)
        if out['ok']:
            out_ok += 1
            last = integ(traj, t, out['twist'], last)
            traj.append(last)
            Cv = out['twist_cov']
            calib.append([t, *out['twist'], Cv[0, 0], Cv[1, 1], Cv[2, 2], Cv[0, 1]])
        elif last is not None:
            pass
    res = dict(cpu_ms=stats(ms), published=out_ok, scans=len(ms), rejected=core.stats['rejected'])
    if traj:
        res['drift'] = drift(gt, traj)
        res['calib'] = analyze.calib(gt, {'/lidar_odom': np.array(calib)}, calib[0][0], calib[-1][0]).get('/lidar_odom')
    return res


def run_vo(tag, gt, params):
    fdir = os.path.join(HERE, 'data', f'{tag}_frames')
    ci = json.load(open(os.path.join(fdir, 'camera_info.json')))
    K_c = np.array(ci['color']['k']).reshape(3, 3)
    K_d = np.array(ci['depth']['k']).reshape(3, 3)
    # camera_optical_frame in base_footprint (v2 mount, from the URDF): base_link z 0.12 + camera_link xyz/rpy
    pitch = math.radians(30)
    R_bl = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    R_lo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    T_bc = tf_mat(R_bl @ R_lo, [0.214974, 0.0, 0.12 + 0.386315])
    if params.pop('T_bc_json', None):
        pass
    core = VisualOdomCore(K_c, K_d, T_bc, **params)
    gyro = []
    bag = os.path.join(HERE, 'data', f'{tag}_bag')
    for topic, m in read_bag(bag, ['/imu/data_fused']):
        gyro.append((st(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
    gyro = np.array(gyro)
    files = sorted(glob.glob(os.path.join(fdir, 'g_*.png')), key=lambda f: float(os.path.basename(f)[2:-4]))
    ms, traj, last, calib, prev_t = [], [], None, [], None
    period = 1.0 / params.get('max_rate', 10.0)
    t_last = -1e9
    for f in files:
        t = float(os.path.basename(f)[2:-4])
        if t - t_last < period - 0.02:
            continue
        t_last = t
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        d = cv2.imread(f.replace('/g_', '/d_'), cv2.IMREAD_UNCHANGED).astype(np.float32) * 1e-3
        d[d == 0] = np.nan
        R = None
        if prev_t is not None:
            sel = (gyro[:, 0] > prev_t) & (gyro[:, 0] <= t)
            if sel.sum() >= 2:
                R = np.eye(3)
                tp = prev_t
                for row in gyro[sel]:
                    R = R @ cv2.Rodrigues(row[1:4] * (row[0] - tp))[0]
                    tp = row[0]
        prev_t = t
        c0 = time.thread_time()
        out = core.process(t, gray, d, R)
        ms.append((time.thread_time() - c0) * 1e3)
        if out['ok']:
            last = integ(traj, t, out['twist'], last)
            traj.append(last)
            Cv = out['twist_cov']
            calib.append([t, *out['twist'], Cv[0, 0], Cv[1, 1], Cv[2, 2], Cv[0, 1]])
    res = dict(cpu_ms=stats(ms), published=core.stats['published'], frames=len(ms), keyframes=core.stats['keyframes'],
               rejected=core.stats['rejected'])
    if traj:
        res['drift'] = drift(gt, traj)
        res['calib'] = analyze.calib(gt, {'/visual_odom': np.array(calib)}, calib[0][0], calib[-1][0]).get('/visual_odom')
    return res


def run_slip(tag, gt, params):
    core = SlipOdomCore(**params)
    bag = os.path.join(HERE, 'data', f'{tag}_bag')
    names = ['front_left', 'front_right', 'rear_left', 'rear_right']
    ms, traj, calib, k = [], [], [], 0
    for topic, m in read_bag(bag, ['/joint_states', '/imu/data_fused', '/terrain/wheel_states', '/motor_model/state']):
        if topic == '/imu/data_fused':
            core.on_imu(st(m), (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                        (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
            continue
        if topic == '/terrain/wheel_states':
            d = json.loads(m.data)
            core.on_states(core.t_last or 0.0, [w['state'] for w in d['wheels']][:4])
            continue
        if topic == '/motor_model/state':
            d = json.loads(m.data)
            if 'tau_load' in d:
                core.on_motor(core.t_last or 0.0, d['tau_load'][:4])
            continue
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n + '_wheel_joint' in idx for n in names):
            continue
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        xy = [(sx * core.P['half_wheelbase'], sy * (core.P['half_track_home'] + (wl if sy > 0 else wr))) for sx, sy in SIGNS]
        c0 = time.thread_time()
        out = core.step(st(m), [m.velocity[idx[n + '_wheel_joint']] for n in names],
                        [m.position[idx[n + '_steer_joint']] for n in names], xy)
        ms.append((time.thread_time() - c0) * 1e3)
        if out is None:
            continue
        traj.append([out['t'], out['x'], out['y'], out['yaw']])
        if k % 10 == 0:
            calib.append([out['t'], out['vx'], out['vy'], out['wz'], *out['var'][:3], 0.0])
        k += 1
    res = dict(cpu_ms=stats(ms), steps=len(ms))
    if traj:
        res['drift'] = drift(gt, traj)
        res['calib'] = analyze.calib(gt, {'/odom_slip': np.array(calib)}, calib[0][0], calib[-1][0]).get('/odom_slip')
    return res


def main():
    tag = sys.argv[1]
    what = [a for a in sys.argv[2:] if a in ('lo', 'vo', 'slip')] or ['lo', 'vo', 'slip']
    params = {}
    for a in sys.argv[2:]:
        if '=' in a:
            k, v = a.split('=', 1)
            params[k] = json.loads(v)
    gt = analyze.load(os.path.join(HERE, 'data', f'{tag}.jsonl'))[0]
    out = {}
    for w in what:
        out[w] = {'lo': run_lo, 'vo': run_vo, 'slip': run_slip}[w](tag, gt, dict(params))
        print(w, json.dumps(out[w]), flush=True)


if __name__ == '__main__':
    main()
