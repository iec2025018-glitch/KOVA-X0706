#!/usr/bin/env python3
"""Sim-only lead-screw model for the four ride-height lifts (masqiller: NEMA17 + T8x2 screw per corner).

Every lift target is published on /lift_controller/commands (swerve_driver for /ride_height, corner_leveler,
demos). The lift controller's own input is remapped to /lift_controller/slewed, and this node feeds it: each
corner moves from where it is towards its target at no more than `speed` (m/s), like the real screw.

Why not the joint velocity limit: DART lets a velocity limit override the position servo, and under the body's
weight the carriage then slides down at the limit speed onto its end stop and stays there (see fix_urdf in
spawn_masqiller.launch.py). So the joint limit is set out of reach in sim and the speed lives here.

Parameters: speed (0.012 m/s), lower/upper (0.0 / 0.080 m), rate (100 Hz).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ['front_left_lift_joint', 'front_right_lift_joint', 'rear_left_lift_joint', 'rear_right_lift_joint']


class LiftActuator(Node):
    def __init__(self):
        super().__init__('lift_actuator')
        self.speed = self.declare_parameter('speed', 0.012).value
        self.lo = self.declare_parameter('lower', 0.0).value
        self.hi = self.declare_parameter('upper', 0.080).value
        rate = self.declare_parameter('rate', 100.0).value
        self.dt = 1.0 / rate
        self.target = None      # last requested positions
        self.cmd = None         # slewed positions sent to the controller
        self.measured = None
        self.pub = self.create_publisher(Float64MultiArray, '/lift_controller/slewed', 10)
        self.create_subscription(Float64MultiArray, '/lift_controller/commands', self.on_target, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_timer(self.dt, self.step)

    def on_js(self, m):
        pos = dict(zip(m.name, m.position))
        if all(j in pos for j in JOINTS):
            self.measured = [pos[j] for j in JOINTS]

    def on_target(self, m):
        if len(m.data) != len(JOINTS):
            self.get_logger().warning(f'expected {len(JOINTS)} lift targets, got {len(m.data)}', throttle_duration_sec=5.0)
            return
        self.target = [min(self.hi, max(self.lo, v)) for v in m.data]
        if self.cmd is None:    # start from where the carriages really are, so the first move is not a jump
            self.cmd = [min(self.hi, max(self.lo, v)) for v in (self.measured or [0.0] * len(JOINTS))]

    def step(self):
        if self.target is None or self.cmd is None:
            return              # nothing requested yet: the self-locking screws hold the body
        d = self.speed * self.dt
        self.cmd = [c + max(-d, min(d, t - c)) for c, t in zip(self.cmd, self.target)]
        self.pub.publish(Float64MultiArray(data=self.cmd))


def main():
    rclpy.init()
    node = LiftActuator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
