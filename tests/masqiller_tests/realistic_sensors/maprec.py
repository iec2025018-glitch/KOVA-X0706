#!/usr/bin/env python3
"""Observer for the noise job: saves elevation-map snapshots (+ pose, reconfig status) while x is in [x0, x1].
usage: maprec.py <out_dir> [x0 x1 period_s]   (changes nothing; exits with the sim)"""
import json, math, os, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String


def rp(q):
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)), math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))


class Rec(Node):
    def __init__(s, out, x0, x1, period):
        super().__init__('maprec', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.out, s.x0, s.x1, s.period = out, x0, x1, period
        os.makedirs(out, exist_ok=True)
        s.pose, s.status, s.last, s.n = None, '{}', -1e9, 0
        s.create_subscription(Odometry, '/odom_gt', s.odom, 20)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'status', m.data), 10)
        s.est = s.true_rp = None
        s.create_subscription(Imu, '/imu/data', lambda m: setattr(s, 'true_rp', rp(m.orientation)), 5)   # gz orientation = truth
        s.create_subscription(Imu, '/imu/data_filtered', lambda m: setattr(s, 'est', rp(m.orientation)), 5)
        s.create_subscription(PointCloud2, '/elevation_map/cells', s.cells, 5)

    def odom(s, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        s.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), p.z)

    def cells(s, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if s.pose is None or not s.x0 <= s.pose[0] <= s.x1 or t - s.last < s.period or s.n >= 600:
            return
        s.last = t
        a = np.frombuffer(m.data, np.float32).reshape(-1, len(m.fields))
        np.savez(f'{s.out}/{s.n:04d}.npz', a=a, fields=[f.name for f in m.fields], pose=s.pose, t=t, status=s.status,
                 att=np.array([*(s.true_rp or (np.nan, np.nan)), *(s.est or (np.nan, np.nan))]))
        s.n += 1


rclpy.init()
a = sys.argv[1:]
rclpy.spin(Rec(a[0], *(float(v) for v in (a[1:4] if len(a) >= 4 else (13.0, 18.0, 1.0)))))
