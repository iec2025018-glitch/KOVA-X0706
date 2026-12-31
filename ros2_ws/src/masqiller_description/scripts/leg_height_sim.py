#!/usr/bin/env python3
"""Sim only: /joint_states lifts -> /leg_height_sensor/raw (Float64MultiArray FL FR RL RR, m) with an assumed
slide-potentiometer error. No URDF change, so no added mass. Parameters: seed, fault (none|broken|stuck|offset),
fault_leg (0..3, -1 = all)."""
import os
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import chassis_feedback_core as cf  # noqa: E402


class Sim(Node):
    def __init__(self):
        super().__init__('leg_height_sim')
        self.model = cf.LegSensorModel(seed=self.declare_parameter('seed', 1).value)
        self.declare_parameter('fault', 'none')
        self.declare_parameter('fault_leg', -1)
        self.pub = self.create_publisher(Float64MultiArray, '/leg_height_sensor/raw', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)

    def on_js(self, m):
        q = dict(zip(m.name, m.position))
        names = [f'{leg}_lift_joint' for leg in cf.LEGS]
        if not all(n in q for n in names):
            return
        fault, leg = self.get_parameter('fault').value, self.get_parameter('fault_leg').value
        self.pub.publish(Float64MultiArray(data=[
            self.model.read(i, q[n], fault if leg in (-1, i) else 'none') for i, n in enumerate(names)]))


def main():
    rclpy.init()
    try:
        rclpy.spin(Sim())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
