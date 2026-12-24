#!/usr/bin/env python3
"""Passive tap on a running sim (read-only): depth + colour + pose frames (replay.py format) and cells snapshots.
  tap.py <out dir> <seconds> [period]"""
import math, os, sys, time
import numpy as np, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
OUT, DUR = sys.argv[1], float(sys.argv[2]); PER = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
os.makedirs(OUT + '/frames', exist_ok=True)
def cloud_arr(m):
    n = m.width * m.height; a = np.frombuffer(bytes(m.data), np.float32).reshape(n, m.point_step // 4)
    return {f.name: a[:, f.offset // 4].copy() for f in m.fields}
class Tap(Node):
    def __init__(s):
        super().__init__('veg_tap', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        s.d = s.c = s.K = s.imu = s.cells = None; s.n = 0; s.nc = 0; s.tl = -1e9; s.tc = -1e9
        s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
        Q = qos_profile_sensor_data
        s.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(s, 'd', m), Q)
        s.create_subscription(Image, '/camera/image_raw', lambda m: setattr(s, 'c', m), Q)
        s.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(s, 'K', m), Q)
        s.create_subscription(Imu, '/imu/data', lambda m: setattr(s, 'imu', m), Q)
        s.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: setattr(s, 'cells', m), 2)
    def step(s):
        t = s.get_clock().now().nanoseconds * 1e-9
        if s.d is None or s.K is None or s.imu is None or t - s.tl < PER:
            return
        try:
            tc = s.tfb.lookup_transform('base_footprint', s.d.header.frame_id, Time()).transform
            tb = s.tfb.lookup_transform('odom', 'base_footprint', Time.from_msg(s.d.header.stamp)).transform
        except Exception:
            return
        s.tl = t
        q = s.imu.orientation
        r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)); p = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        qb = tb.rotation; yaw = math.atan2(2 * (qb.w * qb.z + qb.x * qb.y), 1 - 2 * (qb.y * qb.y + qb.z * qb.z))
        cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(yaw / 2), math.sin(yaw / 2)
        quat = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)  # w x y z
        dd = np.frombuffer(s.d.data, np.float32).reshape(s.d.height, -1)[:, :s.d.width]
        out = dict(t=t, depth=dd.copy(), K=np.array(s.K.k), pose=np.array([tb.translation.x, tb.translation.y, tb.translation.z, yaw]),
                   quat=np.array(quat), T_bc=np.array([tc.translation.x, tc.translation.y, tc.translation.z, tc.rotation.x, tc.rotation.y, tc.rotation.z, tc.rotation.w]),
                   stamp=Time.from_msg(s.d.header.stamp).nanoseconds * 1e-9)
        if s.c is not None:
            out['color'] = np.frombuffer(s.c.data, np.uint8).reshape(s.c.height, -1)[:, :s.c.width * 3].reshape(s.c.height, s.c.width, 3).copy()
        np.savez_compressed(f'{OUT}/frames/f{s.n:04d}.npz', **out); s.n += 1
        if s.cells is not None and t - s.tc > 2.0:
            s.tc = t; np.savez_compressed(f'{OUT}/cells_{s.nc:03d}.npz', robot=out['pose'], **cloud_arr(s.cells)); s.nc += 1
rclpy.init(); n = Tap(); t0 = time.time()
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05); n.step()
print('frames', n.n, 'cells', n.nc)
