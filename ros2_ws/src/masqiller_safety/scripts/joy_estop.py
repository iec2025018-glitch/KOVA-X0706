#!/usr/bin/env python3
"""Gamepad E-stop next to teleop_twist_joy: one button latches the E-stop, a two-button chord requests a reset.

  ros2 run masqiller_safety joy_estop.py --ros-args -p estop_button:=1 -p reset_buttons:=[6,7]
Defaults (Xbox layout in joy_linux): B (1) = E-stop, Back + Start (6 + 7) = reset.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty


class JoyEstop(Node):
    def __init__(self):
        super().__init__('joy_estop')
        self.b_estop = self.declare_parameter('estop_button', 1).value
        self.b_reset = list(self.declare_parameter('reset_buttons', [6, 7]).value)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_e = self.create_publisher(Bool, '/estop', rel)
        self.pub_r = self.create_publisher(Empty, '/safety/reset', rel)
        self.prev_e = self.prev_r = False
        self.create_subscription(Joy, '/joy', self.on_joy, 10)

    def on_joy(self, m):
        b = lambda i: 0 <= i < len(m.buttons) and m.buttons[i] == 1  # noqa: E731
        e = b(self.b_estop)
        r = all(b(i) for i in self.b_reset)
        if e and not self.prev_e:
            self.pub_e.publish(Bool(data=True))
            self.get_logger().warning('E-STOP (gamepad)')
        if r and not self.prev_r:
            self.pub_r.publish(Empty())
            self.get_logger().info('reset requested (gamepad)')
        self.prev_e, self.prev_r = e, r


def main():
    rclpy.init()
    n = JoyEstop()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
