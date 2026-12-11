"""Attitude logger (inside harness.sh, domain 109 / loc_*): Gazebo ground-truth pose (50 Hz) + roll/pitch of
/imu/data (gz = ground truth), /imu/data_filtered, /imu/attitude_fused (20 Hz) + /cmd_vel -> data/<TAG>.jsonl
rows 'gt' / 'att' / 'cmd' (same format as loc_run.py, read by analyze.py). Stops on SIGINT."""
import json
import os
import signal
import sys
import threading

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault('TAG', 'att')
import loc_run as L   # noqa: E402  (asserts domain 109 / loc_ partition)


def main():
    out = open(os.path.join(L.DATA, f'{L.TAG}.jsonl'), 'w', buffering=1)
    rclpy.init()
    n = L.Run(out)
    n.create_subscription(Twist, '/cmd_vel', lambda m: n.w(['cmd', round(n.now(), 3), round(m.linear.x, 3),
                                                             round(m.linear.y, 3), round(m.angular.z, 3)]), 10)
    gt = L.GroundTruth(L.WORLD, n.w)  # noqa: F841
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *a: stop.set())
    signal.signal(signal.SIGTERM, lambda *a: stop.set())
    while not stop.is_set() and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
    out.close()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
