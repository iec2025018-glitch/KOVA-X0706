#!/usr/bin/env python3
"""Passive lidar tap (read-only): /lidar/points (xyz in the sensor frame) + T_base_sensor + odom pose + IMU roll/pitch
per frame, and /elevation_map/cells snapshots.  ltap.py <out dir> <seconds> [period]"""
import math, os, sys, time
import numpy as np, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
OUT, DUR = sys.argv[1], float(sys.argv[2]); PER = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
os.makedirs(OUT + '/clouds', exist_ok=True)
def cloud_arr(m):
    n = m.width * m.height; b = bytes(m.data)
    return {f.name: np.ndarray((n,), '<f4', b, f.offset, (m.point_step,)).copy() for f in m.fields if f.datatype == 7}
class Tap(Node):
    def __init__(s):
        super().__init__('veg_ltap', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        s.l = s.imu = s.cells = None; s.n = s.nc = 0; s.tl = s.tc = -1e9
        s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
        s.create_subscription(PointCloud2, '/lidar/points', lambda m: setattr(s, 'l', m), qos_profile_sensor_data)
        s.create_subscription(Imu, '/imu/data', lambda m: setattr(s, 'imu', m), qos_profile_sensor_data)
        s.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: setattr(s, 'cells', m), 2)
    def step(s):
        m = s.l
        if m is None or s.imu is None:
            return
        st = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        if st - s.tl < PER:
            return
        try:
            tc = s.tfb.lookup_transform('base_footprint', m.header.frame_id, Time()).transform
            tb = s.tfb.lookup_transform('odom', 'base_footprint', Time.from_msg(m.header.stamp)).transform
        except Exception:
            return
        s.tl = st
        q = s.imu.orientation
        r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)); p = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        qb = tb.rotation; yaw = math.atan2(2 * (qb.w * qb.z + qb.x * qb.y), 1 - 2 * (qb.y * qb.y + qb.z * qb.z))
        c = cloud_arr(m); xyz = np.stack([c['x'], c['y'], c['z']], 1)
        np.savez_compressed(f'{OUT}/clouds/c{s.n:04d}.npz', xyz=xyz, stamp=st, frame=m.header.frame_id,
                            pose=np.array([tb.translation.x, tb.translation.y, tb.translation.z, yaw]), rp=np.array([r, p]),
                            T_bs=np.array([tc.translation.x, tc.translation.y, tc.translation.z, tc.rotation.x, tc.rotation.y, tc.rotation.z, tc.rotation.w]))
        s.n += 1
        if s.cells is not None and st - s.tc > 2.0:
            s.tc = st; np.savez_compressed(f'{OUT}/cells_{s.nc:03d}.npz', robot=np.array([tb.translation.x, tb.translation.y, tb.translation.z, yaw]), **cloud_arr(s.cells)); s.nc += 1
rclpy.init(); n = Tap(); t0 = time.time()
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05); n.step()
print('clouds', n.n, 'cells', n.nc)
