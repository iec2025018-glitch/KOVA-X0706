#!/usr/bin/env python3
"""Drive straight for a fixed time and report what the ground did to the robot.

  ros2 run swerve_sim_env yosemite_drive_test.py --ros-args -p speed:=0.6 -p duration:=12.0

Prints JSON: distance, mean speed vs command (slip), sink (z drop below the start),
peak pitch/roll, and the fraction of time each surface was under the wheels
(from /terrain/surface, published by the TerrainZones system).
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class DriveTest(Node):
    def __init__(self):
        super().__init__('yosemite_drive_test')
        self.declare_parameter('speed', 0.6)
        self.declare_parameter('duration', 12.0)
        self.declare_parameter('settle', 3.0)
        self.declare_parameter('heading', 0.0)            # world yaw to drive along (rad)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 20)
        self.create_subscription(String, '/terrain/surface', self.on_surface, 20)
        self.odom = []
        self.surfaces = {}
        self.force = {}

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odom.append((t, p.x, p.y, p.z, roll, pitch, yaw))

    def on_surface(self, m):
        for item in m.data.split(';'):
            if '=' in item:
                _, s = item.split('=', 1)
                s, _, f = s.partition(':')
                self.surfaces[s] = self.surfaces.get(s, 0) + 1
                if f:
                    self.force.setdefault(s, []).append(float(f))

    def sim_now(self):
        return self.odom[-1][0] if self.odom else None

    def spin_until(self, pred, wall_timeout):
        t0 = time.time()
        while rclpy.ok() and not pred() and time.time() - t0 < wall_timeout:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        speed = self.get_parameter('speed').value
        dur = self.get_parameter('duration').value
        settle = self.get_parameter('settle').value
        self.spin_until(lambda: len(self.odom) > 5, 120)
        if not self.odom:
            return {'error': 'no /ground_truth/odom'}
        t_settle = self.sim_now() + settle
        self.spin_until(lambda: self.sim_now() >= t_settle, 300)
        start = self.odom[-1]
        self.surfaces.clear()
        self.force.clear()
        # drive along the robot's own heading (body-frame +x)
        t_end = start[0] + dur
        wall0 = time.time()
        while rclpy.ok() and self.sim_now() < t_end and time.time() - wall0 < dur * 20:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = speed
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        for _ in range(10):
            self.pub.publish(TwistStamped())
            rclpy.spin_once(self, timeout_sec=0.02)
        end = self.odom[-1]
        seg = [o for o in self.odom if start[0] <= o[0] <= end[0]]
        dist = math.hypot(end[1] - start[1], end[2] - start[2])
        sim_dt = end[0] - start[0]
        wall_dt = time.time() - wall0
        tot = sum(self.surfaces.values()) or 1
        return {
            'start': [round(v, 2) for v in start[1:4]],
            'distance_m': round(dist, 3),
            'mean_speed_ms': round(dist / max(sim_dt, 1e-6), 3),
            'command_ms': speed,
            'slip_ratio': round(1 - dist / max(sim_dt, 1e-6) / speed, 3),
            'dz_m': round(end[3] - start[3], 3),
            'max_abs_roll_deg': round(max(abs(math.degrees(o[4])) for o in seg), 1),
            'max_abs_pitch_deg': round(max(abs(math.degrees(o[5])) for o in seg), 1),
            'rtf_during_drive': round(sim_dt / max(wall_dt, 1e-6), 3),
            'resistance_N_per_wheel': {k: round(sum(v) / len(v), 1) for k, v in self.force.items() if k != 'air'},
            'surfaces': {k: round(v / tot, 3) for k, v in sorted(self.surfaces.items(), key=lambda kv: -kv[1])},
        }


def main():
    rclpy.init()
    n = DriveTest()
    try:
        print(json.dumps(n.run()), flush=True)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
