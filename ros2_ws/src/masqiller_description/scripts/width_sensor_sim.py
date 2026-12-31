#!/usr/bin/env python3
"""Sim only: /joint_states width joints -> /width_sensor/ratio (Float64, 0..1) through the draw-wire error model.
Parameters: seed, fault (none | broken_wire | stuck | offset; can be changed while running)."""
import os
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import width_sensor_core as wc  # noqa: E402


class Sim(Node):
    def __init__(self):
        super().__init__('width_sensor_sim')
        self.model = wc.SensorModel(seed=self.declare_parameter('seed', 1).value)
        self.declare_parameter('fault', 'none')
        self.pub = self.create_publisher(Float64, '/width_sensor/ratio', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)

    def on_js(self, m):
        q = dict(zip(m.name, m.position))
        if 'width_left_joint' in q and 'width_right_joint' in q:
            ext = wc.true_extension(q['width_left_joint'], q['width_right_joint'])
            self.pub.publish(Float64(data=self.model.read(ext, self.get_parameter('fault').value)))


def main():
    rclpy.init()
    try:
        rclpy.spin(Sim())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
