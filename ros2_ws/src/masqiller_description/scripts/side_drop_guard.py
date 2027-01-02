#!/usr/bin/env python3
"""Stops motion towards a drop beside the rover (change 66). Velocity filter: cmd_in -> cmd_out, only reduces.

Subscribes  /tof/{fl,fr,bl,br}_side (LaserScan), /joint_states, cmd_in (Twist), width_in (Float64)
Publishes   cmd_out (Twist), width_out (Float64: no widening while a side is over a drop), /side_drop (String JSON)
Ground      plane through the four wheel contacts (TF), so a side slope or an uneven lift posture is not a "drop".
A sensor that never reported changes nothing; one that goes silent keeps its last answer.
"""
import json
import math

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64, String

import side_drop_core as core

WHEELS = ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel')


class SideDropGuard(Node):
    def __init__(self):
        super().__init__('side_drop_guard')
        p = self.declare_parameter
        self.depth = p('drop_depth', 0.08).value
        self.wheel_r = p('wheel_radius', 0.040).value
        self.base = p('base_frame', 'base_footprint').value
        self.latch = {c: core.Latch() for c in core.CORNERS}
        self.plane = None
        self.q = None
        self.cmd, self.t_cmd = Twist(), -1e9
        self.tf_buf = tf2_ros.Buffer()
        self.tf = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(Twist, p('cmd_out', '/cmd_vel_drop').value, 10)
        self.pub_w = self.create_publisher(Float64, p('width_out', '/track_width_offset_drop').value, 10)
        self.pub_s = self.create_publisher(String, '/side_drop', 10)
        self.create_subscription(Twist, p('cmd_in', '/cmd_vel').value, self.on_cmd, 10)
        self.create_subscription(Float64, p('width_in', '/track_width_offset').value, self.on_width, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        for c in core.CORNERS:
            self.create_subscription(LaserScan, f'/tof/{c}_side', lambda m, c=c: self.on_scan(m, c),
                                     qos_profile_sensor_data)
        self.create_timer(0.1, self.update_plane)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drops(self):
        return {c for c, l in self.latch.items() if l.on}

    def frame(self, name):
        try:
            tf = self.tf_buf.lookup_transform(self.base, name, rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return None
        q, t = tf.rotation, tf.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        # origin and x axis (the beam) of the frame
        return np.array([t.x, t.y, t.z]), np.array([1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)])

    def update_plane(self):
        pts = [self.frame(f) for f in WHEELS]
        if all(pts):
            self.plane = core.ground_plane([(o[0], o[1], o[2] - self.wheel_r) for o, _ in pts])

    def on_scan(self, m, c):
        f = self.frame(m.header.frame_id)
        if f is None or self.plane is None:
            return
        r = [v for v in m.ranges if math.isfinite(v)]
        r = min(r) if r else (m.ranges[len(m.ranges) // 2] if len(m.ranges) else math.nan)
        before = self.latch[c].on
        after = self.latch[c].update(core.is_drop(float(r), f[0], f[1], self.plane, self.depth))
        if after != before:
            self.get_logger().info(f'{c}: {"DROP beside the rover" if after else "ground again"} (range {r:.3f} m)')
            self.pub_s.publish(String(data=json.dumps(dict(drops=sorted(self.drops())))))
            if self.now() - self.t_cmd < 0.5:
                self.pub.publish(self.filtered(self.cmd))

    def filtered(self, m):
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = core.filter_twist(m.linear.x, m.linear.y, m.angular.z, self.drops())
        return out

    def on_cmd(self, m):
        self.cmd, self.t_cmd = m, self.now()
        self.pub.publish(self.filtered(m))

    def on_js(self, m):
        q = [m.position[i] for i, n in enumerate(m.name) if n.startswith('width_') and i < len(m.position)]
        if q:
            self.q = sum(q) / len(q)

    def on_width(self, m):
        if self.drops() and self.q is not None and m.data > self.q:
            self.pub_w.publish(Float64(data=float(self.q)))
        else:
            self.pub_w.publish(m)


def main():
    rclpy.init()
    n = SideDropGuard()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # shutting down can invalidate the context while waiting: only that is ignored
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
