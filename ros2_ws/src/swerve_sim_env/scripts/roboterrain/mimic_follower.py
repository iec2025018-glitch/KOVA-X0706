#!/usr/bin/env python3
"""Sim-only stand-in for URDF <mimic> joints (this gz-physics/DART build has no mimic constraints).

The real robot couples these joints mechanically (masqiller: the belt cascade of the telescopic width
stages, the parallelogram suspension arms). In simulation each follower joint is a normal joint driven
by a position controller; this node commands it to  multiplier * master + offset  from the master's
*measured* position in /joint_states, so the followers track whatever the master really does.

Parameter followers: list of "follower:master:multiplier[:offset]" strings.
Publishes std_msgs/Float64MultiArray on <controller>/commands in the order of the followers list.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class MimicFollower(Node):
    def __init__(self):
        super().__init__('mimic_follower')
        spec = self.declare_parameter('followers', ['']).value
        self.controller = self.declare_parameter('controller', 'follower_controller').value
        self.rules = []
        for s in spec:
            if not s:
                continue
            parts = s.split(':')
            self.rules.append((parts[0], parts[1], float(parts[2]), float(parts[3]) if len(parts) > 3 else 0.0))
        self.pub = self.create_publisher(Float64MultiArray, f'/{self.controller}/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.get_logger().info(f'{len(self.rules)} mimic followers -> /{self.controller}/commands')

    def on_js(self, m):
        pos = dict(zip(m.name, m.position))
        self.pub.publish(Float64MultiArray(data=[k * pos.get(master, 0.0) + off for _, master, k, off in self.rules]))


def main():
    rclpy.init()
    n = MimicFollower()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
