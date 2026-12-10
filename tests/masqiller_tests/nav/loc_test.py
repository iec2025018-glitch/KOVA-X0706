"""Phases 2-4: wheel odometry square, EKF spin/square, TF tree, /scan vs known world geometry, ToF sanity.

Run by harness_w.sh with LAUNCH_EXTRA containing odom_tf:=false (the EKF owns odom -> base_footprint).
Flat world masqiller_test; spawn at (0, -3.5) yaw 0 so post_a, post_b, the kerb and the platform are in view
and a 2 m square (+x, +y, -x, -y) stays clear of them.
"""
import json
import math
import os
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import LOGS, TAG, gt, start, stop, wrap, yaw_of  # noqa: E402

# known world (masqiller_test.sdf), 2D outlines
POSTS = {'post_a': (1.0, 1.2, 0.05), 'post_b': (2.5, -1.0, 0.05)}
BOXES = {'kerb_60mm': (1.35, 1.65, -1.0, 1.0), 'platform_250mm': (-3.5, -1.5, -1.0, 1.0)}


def dist_to_world(px, py):
    best, name = 1e9, None
    for n, (cx, cy, r) in POSTS.items():
        d = abs(math.hypot(px - cx, py - cy) - r)
        if d < best:
            best, name = d, n
    for n, (x0, x1, y0, y1) in BOXES.items():
        dx = max(x0 - px, 0, px - x1)
        dy = max(y0 - py, 0, py - y1)
        d = math.hypot(dx, dy) if (dx or dy) else min(px - x0, x1 - px, py - y0, y1 - py)
        if d < best:
            best, name = d, n
    return best, name


class T(Node):
    def __init__(s):
        super().__init__('loc_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.last = {}
        for topic in ('/odom', '/odometry/filtered', '/ekf_imuyaw/odom'):
            s.create_subscription(Odometry, topic, lambda m, t=topic: s.last.__setitem__(t, m), 20)
        s.scans = []
        s.create_subscription(LaserScan, '/scan', lambda m: s.scans.append(m), 10)
        s.tof = {}
        for c in ('fl', 'fr', 'bl', 'br'):
            for k in ('obstacle', 'cliff'):
                s.create_subscription(LaserScan, f'/tof/{c}_{k}', lambda m, t=f'{c}_{k}': s.tof.__setitem__(t, m),
                                      qos_profile_sensor_data)
        s.tofpts = {}
        for k in ('obstacle', 'cliff'):
            s.create_subscription(PointCloud2, f'/tof/{k}_points', lambda m, t=k: s.tofpts.__setitem__(t, m), 10)
        s.cloud = None
        s.create_subscription(PointCloud2, '/lidar/points', lambda m: setattr(s, 'cloud', m), qos_profile_sensor_data)
        s.tfb = Buffer()
        s.tfl = TransformListener(s.tfb, s)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_for(s, sim_s, v=(0.0, 0.0, 0.0)):
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = map(float, v)
            s.cmd.publish(t)
            rclpy.spin_once(s, timeout_sec=0.02)

    def pose(s, topic):
        m = s.last.get(topic)
        if m is None:
            return None
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def snap(s):
        return dict(gt=gt(), est={k: s.pose(k) for k in ('/odom', '/odometry/filtered', '/ekf_imuyaw/odom')})


def rel(a, b):
    """pose b expressed in the frame of pose a (x, y, yaw)."""
    c, sn = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + sn * dy, -sn * dx + c * dy, wrap(b[2] - a[2]))


def compare(s0, s1):
    g0 = (s0['gt']['x'], s0['gt']['y'], s0['gt']['yaw'])
    g1 = (s1['gt']['x'], s1['gt']['y'], s1['gt']['yaw'])
    g = rel(g0, g1)
    out = {'gt_rel': [round(v, 4) for v in g]}
    for k in s0['est']:
        if s0['est'][k] is None or s1['est'][k] is None:
            continue
        e = rel(s0['est'][k], s1['est'][k])
        out[k] = dict(rel=[round(v, 4) for v in e], pos_err_m=round(math.hypot(e[0] - g[0], e[1] - g[1]), 4),
                      yaw_err_deg=round(math.degrees(wrap(e[2] - g[2])), 3))
    return out


def scan_check(n, g, nscans=10):
    """Finite scan points -> world (gt pose of base_footprint) -> distance to the known 2D outlines."""
    n.scans.clear()
    t_end = time.time() + 90
    while len(n.scans) < nscans and time.time() < t_end:
        n.spin_for(0.1)
    if len(n.scans) < nscans:
        return dict(error=f'only {len(n.scans)} scans in 90 s')
    errs, per, far, far_pts = [], {}, 0, {}
    c, s = math.cos(g['yaw']), math.sin(g['yaw'])
    rmin_all = 1e9
    for m in n.scans[-nscans:]:
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r):
                continue
            rmin_all = min(rmin_all, r)
            a = m.angle_min + i * m.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            wx, wy = g['x'] + c * lx - s * ly, g['y'] + s * lx + c * ly
            d, name = dist_to_world(wx, wy)
            if d > 0.15:
                far += 1
                key = (int(round(math.degrees(a))) // 5 * 5, round(r, 1))
                far_pts[key] = far_pts.get(key, 0) + 1
                continue
            errs.append(d)
            per.setdefault(name, []).append((d, r))
    out = dict(points=len(errs) + far, matched=len(errs), unmatched=far, min_range=round(rmin_all, 3),
               unmatched_bins_deg_range=sorted(([k[0], k[1], v] for k, v in far_pts.items()), key=lambda e: -e[2])[:25],
               mean_err_m=round(float(np.mean(errs)), 4) if errs else None,
               p95_err_m=round(float(np.percentile(errs, 95)), 4) if errs else None,
               per_object={k: dict(n=len(v), mean_err_m=round(float(np.mean([d for d, _ in v])), 4),
                                   range_m=[round(min(r for _, r in v), 2), round(max(r for _, r in v), 2)])
                           for k, v in per.items()})
    # post ranges: expected (from gt) vs measured (min in +-3 deg around the expected bearing)
    m = n.scans[-1]
    for name, (cx, cy, rad) in POSTS.items():
        dx, dy = cx - g['x'], cy - g['y']
        exp_r = math.hypot(dx, dy) - rad
        b = wrap(math.atan2(dy, dx) - g['yaw'])
        rs = [r for i, r in enumerate(m.ranges) if math.isfinite(r)
              and abs(wrap(m.angle_min + i * m.angle_increment - b)) < math.radians(3)]
        out[name] = dict(bearing_deg=round(math.degrees(b), 1), expected_m=round(exp_r, 3),
                         measured_m=round(min(rs), 3) if rs else None,
                         err_m=round(min(rs) - exp_r, 3) if rs else None)
    return out


def cloud_probe(n):
    """raw L2 cloud: per ring elevation, nearest finite hit and its z in base_footprint (ground rings, self-hits)."""
    from sensor_msgs_py import point_cloud2 as pc2
    m = n.cloud
    a = pc2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True)
    a = a[np.isfinite(a).all(axis=1)]
    r3 = np.linalg.norm(a, axis=1)
    el = np.degrees(np.arcsin(a[:, 2] / np.maximum(r3, 1e-6)))
    zb = a[:, 2] + 0.4785                      # lidar_link is 0.4785 above base_footprint (URDF, level)
    rh = np.hypot(a[:, 0], a[:, 1])
    out = dict(frame=m.header.frame_id, n=int(len(a)), width=m.width, height=m.height, rings=[])
    for e in sorted(set(np.round(el[r3 > 1.0]).astype(int)))[:6]:
        sel = (np.round(el).astype(int) == e) & (r3 > 1.0)
        out['rings'].append(dict(elev_deg=int(e), n=int(sel.sum()), rh_median=round(float(np.median(rh[sel])), 2),
                                 z_median=round(float(np.median(zb[sel])), 3)))
    near = r3 < 0.6
    out['self_hits'] = dict(n=int(near.sum()), xyz_sample=np.round(a[near][:10] + [0, 0, 0.4785], 2).tolist())
    return out


def tof_probe(n):
    out = {}
    for k, m in sorted(n.tof.items()):
        try:
            tf = n.tfb.lookup_transform('base_footprint', m.header.frame_id, Time())
            tr = tf.transform
            tfd = dict(t=[tr.translation.x, tr.translation.y, tr.translation.z],
                       q=[tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
        except Exception as e:
            tfd = str(e)
        out[k] = dict(frame=m.header.frame_id, n=len(m.ranges), angle=[m.angle_min, m.angle_max, m.angle_increment],
                      range=[m.range_min, m.range_max], ranges=[round(r, 4) for r in m.ranges], tf=tfd)
    out['points'] = {k: v.width for k, v in n.tofpts.items()}
    return out


def main():
    rep = {}
    rclpy.init()
    n = T()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    # EKF + scan + ToF (the package launch file), plus a gyro-only EKF twin (no TF) for comparison
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'localization')
    share = os.popen('ros2 pkg prefix masqiller_navigation').read().strip() + '/share/masqiller_navigation/config/ekf.yaml'
    import yaml
    cfg = yaml.safe_load(open(share))
    p = cfg['ekf_filter_node']['ros__parameters']
    # reference twin: also fuses the /imu/data orientation (= Gazebo ground truth, not for real use)
    p.update(publish_tf=False, imu0_config=[False] * 5 + [True] + [False] * 5 + [True] + [False] * 3,
             imu0_relative=True, use_sim_time=True)
    tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump({'ekf_imuyaw': {'ros__parameters': p}}, tmp)
    tmp.close()
    gyro = start(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', '__node:=ekf_imuyaw',
                  '--params-file', tmp.name, '-r', 'odometry/filtered:=/ekf_imuyaw/odom'], 'ekf_imuyaw')
    for tr in ('configure', 'activate'):
        os.system(f'timeout 30 ros2 lifecycle set /ekf_imuyaw {tr} > /dev/null 2>&1')
    try:
        t_end = time.time() + 120
        while (len(n.last) < 3 or not n.scans) and time.time() < t_end:
            n.spin_for(0.2)
        rep['topics_up'] = sorted(n.last) + (['/scan'] if n.scans else [])
        n.spin_for(3.0)
        # ---- Phase 4: scan vs world, robot still; drift at rest
        s0 = n.snap()
        rep['scan_rest'] = scan_check(n, s0['gt'])
        rep['tof'] = tof_probe(n)
        try:
            rep['cloud'] = cloud_probe(n)
        except Exception as e:
            rep['cloud'] = str(e)
        n.spin_for(10.0)
        s1 = n.snap()
        rep['rest_drift_10s'] = compare(s0, s1)
        rep['scan_rest_after_10s'] = scan_check(n, s1['gt'])
        # TF tree
        cwd = os.getcwd()
        os.chdir(LOGS)
        os.system(f'timeout 60 ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true > {LOGS}/view_frames_{TAG}.txt 2>&1')
        os.chdir(cwd)
        # ---- Phase 3: spin in place 2 turns at 0.5 rad/s
        a = n.snap()
        n.spin_for(4 * math.pi / 0.5 + 0.5, (0, 0, 0.5))
        n.spin_for(3.0)
        b = n.snap()
        rep['spin_2turns'] = compare(a, b)
        # ---- Phase 2/3: holonomic 2 m square at 0.3 m/s (no rotation)
        a = n.snap()
        for v in ((0.3, 0, 0), (0, 0.3, 0), (-0.3, 0, 0), (0, -0.3, 0)):
            n.spin_for(2.0 / 0.3, v)
            n.spin_for(1.5)
        b = n.snap()
        rep['square_holonomic'] = compare(a, b)
        # ---- drive-and-turn square: 2 m forward, turn +90 deg in place, x4
        a = n.snap()
        corners = []
        for _ in range(4):
            n.spin_for(2.0 / 0.3, (0.3, 0, 0))
            n.spin_for(1.0)
            n.spin_for((math.pi / 2) / 0.5, (0, 0, 0.5))
            n.spin_for(1.5)
            corners.append(compare(a, n.snap()))
        rep['square_drive_turn'] = corners[-1]
        rep['square_drive_turn_corners'] = corners
        rep['scan_end'] = scan_check(n, n.snap()['gt'])
    finally:
        try:
            n.spin_for(0.5)
        except Exception:
            pass
        stop(gyro)
        stop(loc)
        os.unlink(tmp.name)
    print('REPORT ' + json.dumps(rep))


if __name__ == '__main__':
    main()
