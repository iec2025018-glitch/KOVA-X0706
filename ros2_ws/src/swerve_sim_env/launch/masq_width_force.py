#!/usr/bin/env python3
"""Relay for the opt-in force-limited width drive (spawn_masqiller.launch.py width_effort:=<N>):
/width_controller/commands [left, right] -> /width_force/left, /width_force/right (bridged to the gz
JointPositionController of each width joint, force mode, cmd_max = the limit)."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


def main():
    rclpy.init()
    n = Node('width_force_relay')
    pubs = [n.create_publisher(Float64, f'/width_force/{s}', 10) for s in ('left', 'right')]

    def on_cmd(m):
        for p, v in zip(pubs, m.data):
            p.publish(Float64(data=float(v)))

    n.create_subscription(Float64MultiArray, '/width_controller/commands', on_cmd, 10)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
