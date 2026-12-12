#!/usr/bin/env python3
"""nav_test.py + slip recording (SLIP_LOCALISATION_12DEC.md): run_rt.sh <tag> slip_trace.py <world> (same env as
nav_test.py). Diagnosis only; nav_test.py runs unchanged as __main__.

Starts (own sessions, same ROS domain / GZ partition, so harness.sh cleanup also finds them by environ):
  - slip_rec.py: gz ground truth -> /sliptrace/gt + logs/slipgt_<TAG>.jsonl;
  - SHADOW=1 (default): slip_shadow.launch.py (slip / visual / lidar odometry + shadow EKFs, never fed to Nav2);
  - ros2 bag record (mcap) of the light topics -> logs/slipbag_<TAG>/ (wheel + steer joint states, cmd_vel chain,
    /odom, EKF output, IMU, shadow sources and EKFs, /scan, GT).
"""
import os
import runpy
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import LOGS, TAG, start, stop  # noqa: E402

TOPICS = ['/joint_states', '/cmd_vel', '/cmd_vel_safe', '/cmd_vel_nav', '/cmd_vel_smoothed', '/odom',
          '/odometry/filtered', '/imu/data', '/imu/data_unbiased', '/imu/data_fused', '/sliptrace/gt', '/odom_slip', '/odom_slip/info',
          '/visual_odom', '/visual_odom/info', '/lidar_odom', '/lidar_odom/info', '/odometry/sh_vis',
          '/odometry/sh_fused', '/scan', '/tf_static', '/wheel_controller/commands', '/steering_controller/commands',
          '/terrain/wheel_states', '/motor_model/state', '/odometry/slip_gate', '/odom_gated', '/odom_gated/info']

procs = [start([sys.executable, os.path.join(HERE, 'slip_rec.py')], 'sliprec')]
if os.environ.get('SHADOW', '1') == '1':
    procs.append(start(['ros2', 'launch', os.path.join(HERE, 'slip_shadow.launch.py'),
                        'shadow_ekfs:=' + os.environ.get('SHADOW_EKFS', 'sh_vis,sh_fused')], 'shadow'))
bag_dir = os.path.join(LOGS, f'slipbag_{TAG}')
if os.path.exists(bag_dir):
    os.rename(bag_dir, bag_dir + f'_old{int(time.time())}')
procs.append(start(['ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', bag_dir, '--topics'] + TOPICS,
                   'slipbag'))
rc = 0
try:
    sys.argv = [os.path.join(HERE, 'nav_test.py')] + sys.argv[1:]
    runpy.run_path(os.path.join(HERE, 'nav_test.py'), run_name='__main__')
except SystemExit as e:
    rc = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
finally:
    for p in reversed(procs):
        try:
            stop(p, grace=10.0)
        except Exception:  # noqa: BLE001
            pass
sys.exit(rc)
