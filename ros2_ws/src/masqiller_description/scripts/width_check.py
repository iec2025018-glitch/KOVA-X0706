#!/usr/bin/env python3
"""Cross-check of the draw-wire width sensor (sim and real robot) + width command gate.

In   /width_sensor/ratio  Float64 0..1; /joint_states width joints (the STEP COUNT on the real robot);
     in_topic (Float64, width offset command); /width_sensor/reset (std_msgs/Empty)
Out  /width_measured      Float64 track width (m), published ONLY while valid (never a guess)
     /width_sensor/status String JSON {valid, fault, last_valid_m}
     out_topic (Float64)  the command passed through; on a fault: the current step-count position (width held)
The gate only holds the width if the driver listens to out_topic instead of in_topic
(swerve_driver remap /track_width_offset:=/track_width_offset_checked). Before the first valid reading and while
a mismatch is still inside its time window, commands pass through unchanged.
"""
import json
import os
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import width_sensor_core as wc  # noqa: E402


class Check(Node):
    def __init__(self):
        super().__init__('width_check')
        self.chk = wc.Checker()
        self.warned = None
        self.valid = False
        in_topic = self.declare_parameter('in_topic', '/track_width_offset').value
        out_topic = self.declare_parameter('out_topic', '/track_width_offset_checked').value
        self.pub_w = self.create_publisher(Float64, '/width_measured', 10)
        self.pub_s = self.create_publisher(String, '/width_sensor/status', 10)
        self.pub_c = self.create_publisher(Float64, out_topic, 10)
        self.create_subscription(Float64, '/width_sensor/ratio', self.on_ratio, 20)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Float64, in_topic, self.on_cmd, 10)
        self.create_subscription(Empty, '/width_sensor/reset', lambda m: self.chk.reset(), 1)
        self.create_timer(0.1, self.on_timer)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        q = dict(zip(m.name, m.position))
        if 'width_left_joint' in q:
            self.chk.set_steps(q['width_left_joint'], q.get('width_right_joint', q['width_left_joint']), self.now())

    def on_ratio(self, m):
        w = self.chk.sample(m.data, self.now())
        self.valid = w is not None
        if self.valid:
            self.pub_w.publish(Float64(data=w))

    def on_cmd(self, m):
        if not self.chk.fault:
            self.pub_c.publish(m)

    def on_timer(self):
        fault = self.chk.tick(self.now())
        if fault:
            self.valid = False
            hold = self.chk.hold_command()
            if fault != self.warned:
                self.get_logger().warning(f'width sensor fault: {fault}; width held until /width_sensor/reset')
                self.hold = hold
            if self.hold is not None:
                self.pub_c.publish(Float64(data=self.hold))     # one fixed value: the motor stops there
        self.warned = fault
        self.pub_s.publish(String(data=json.dumps(
            {'valid': self.valid, 'fault': fault, 'last_valid_m': self.chk.last_valid})))


def main():
    rclpy.init()
    try:
        rclpy.spin(Check())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
