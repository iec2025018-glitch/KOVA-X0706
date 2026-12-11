#!/usr/bin/env python3
"""Extract the EKF inputs of a loc run bag to <out_dir>/<TAG>_ekfin.npz (needs ROS sourced for rosbag2_py).

  python3 extract_bag.py <TAG> [out_dir]

odometry topics -> rows [t, vx, vy, wz, Ctw(3x3 vx,vy,wz) 9 values, x, y, yaw, Cpose(3x3 x,y,yaw) 9 values]
imu topics      -> rows [t, wx, wy, wz, var_wz, ax, ay, az, roll, pitch, yaw, ori_cov0, ori_cov_yaw]
"""
import math
import os
import sys

import numpy as np

LOC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sys.path.insert(0, LOC)
from replay import read_bag, st  # noqa: E402

ODOM = ['/odom', '/odom_slip', '/lidar_odom', '/visual_odom']
IMU = ['/imu/data_fused', '/imu/data', '/imu/data_filtered']
IX = (0, 1, 5)


def main():
    tag = sys.argv[1]
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cache')
    os.makedirs(out_dir, exist_ok=True)
    out = {k: [] for k in ODOM + IMU}
    for topic, m in read_bag(os.path.join(LOC, 'data', f'{tag}_bag'), ODOM + IMU):
        if topic in ODOM:
            tw, p, q = m.twist.twist, m.pose.pose.position, m.pose.pose.orientation
            Ct, Cp = np.array(m.twist.covariance).reshape(6, 6), np.array(m.pose.covariance).reshape(6, 6)
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            out[topic].append([st(m), tw.linear.x, tw.linear.y, tw.angular.z, *Ct[np.ix_(IX, IX)].ravel(),
                               p.x, p.y, yaw, *Cp[np.ix_(IX, IX)].ravel()])
        else:
            q, w, a = m.orientation, m.angular_velocity, m.linear_acceleration
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            out[topic].append([st(m), w.x, w.y, w.z, m.angular_velocity_covariance[8], a.x, a.y, a.z, roll, pitch, yaw,
                               m.orientation_covariance[0], m.orientation_covariance[8]])
    path = os.path.join(out_dir, f'{tag}_ekfin.npz')
    np.savez(path, **{k: np.array(v) for k, v in out.items()})
    print(path, {k: len(v) for k, v in out.items()})


if __name__ == '__main__':
    main()
