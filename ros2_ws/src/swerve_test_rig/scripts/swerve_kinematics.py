#!/usr/bin/env python3
"""Swerve kinematics for a chassis whose wheelbase and track change while driving.

in : /cmd_vel (TwistStamped), /chassis_cmd (Vector3: x=outer length, y=outer width [m]),
     /joint_states
out: steering / drive / scissor controller commands, /odom + TF, costmap footprint
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, Polygon, TransformStamped, TwistStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

CORNERS = ['fl', 'fr', 'rl', 'rr']
SIGNS = np.array([(1, 1), (1, -1), (-1, 1), (-1, -1)], float)
WHEEL_R, WHEEL_W = 0.075, 0.05
HALF_MIN = np.array([0.15, 0.175])           # half wheelbase, half track
HALF_MAX = np.array([0.25, 0.285])
OUTER_PAD = np.array([2 * WHEEL_R, WHEEL_W])  # outer size = 2 * half + pad
SLIDE_RATE = 0.08                            # m/s per slider


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SwerveKinematics(Node):
    def __init__(self):
        super().__init__('swerve_kinematics')
        self.cmd = np.zeros(3)
        self.cmd_time = None
        self.target = HALF_MIN.copy()
        self.setpoint = HALF_MIN.copy()       # rate limited slider command
        self.rate = np.zeros(2)
        self.joints = {}
        self.steer = [0.0] * 4
        self.odom = np.zeros(3)
        self.last = None
        self.pub_steer = self.create_publisher(Float64MultiArray, '/steering_controller/commands', 10)
        self.pub_drive = self.create_publisher(Float64MultiArray, '/drive_controller/commands', 10)
        self.pub_slide = self.create_publisher(Float64MultiArray, '/scissor_controller/commands', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_foot = [self.create_publisher(Polygon, f'/{c}_costmap/footprint', 10)
                         for c in ('local', 'global')]
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Vector3, '/chassis_cmd', self.on_chassis, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_timer(0.01, self.step)
        self.create_timer(0.2, self.publish_footprint)

    def on_cmd(self, m):
        self.cmd = np.array([m.twist.linear.x, m.twist.linear.y, m.twist.angular.z])
        self.cmd_time = self.get_clock().now()

    def on_chassis(self, m):
        want = (np.array([m.x, m.y]) - OUTER_PAD) / 2
        self.target = np.clip(want, HALF_MIN, HALF_MAX)

    def on_joints(self, m):
        for i, name in enumerate(m.name):
            self.joints[name] = (m.position[i], m.velocity[i])

    def wheel_positions(self):
        """Measured module positions in base_link."""
        pos = []
        for c, s in zip(CORNERS, SIGNS):
            ext = np.array([self.joints[f'{c}_xslide_joint'][0], self.joints[f'{c}_yslide_joint'][0]])
            pos.append(s * (HALF_MIN + ext))
        return pos

    def step(self):
        now = self.get_clock().now()
        if self.last is None or not self.joints:
            self.last = now
            return
        dt = (now - self.last).nanoseconds * 1e-9
        if dt <= 0:
            return
        self.last = now

        move = np.clip(self.target - self.setpoint, -SLIDE_RATE * dt, SLIDE_RATE * dt)
        self.setpoint += move
        self.rate = move / dt
        ext = self.setpoint - HALF_MIN
        self.pub_slide.publish(Float64MultiArray(data=[float(ext[0])] * 4 + [float(ext[1])] * 4))

        vx, vy, wz = self.cmd
        if self.cmd_time is None or (now - self.cmd_time).nanoseconds * 1e-9 > 0.5:
            vx = vy = wz = 0.0
        driving = abs(vx) + abs(vy) + abs(wz) > 1e-3
        steer_cmd, drive_cmd = [], []
        for i, (r, s) in enumerate(zip(self.wheel_positions(), SIGNS)):
            # rigid-body velocity plus the module's own motion while reconfiguring
            ux = vx - wz * r[1] + s[0] * self.rate[0]
            uy = vy + wz * r[0] + s[1] * self.rate[1]
            speed = math.hypot(ux, uy)
            current = self.joints[f'{CORNERS[i]}_steer_joint'][0]
            if speed > 0.008:
                angle = math.atan2(uy, ux)
                # of the two equivalent solutions inside +-180 deg, take the nearest
                options = [(angle, speed), (wrap(angle + math.pi), -speed)]
                angle, speed = min(options, key=lambda o: abs(o[0] - current))
                self.steer[i] = angle
                speed *= max(0.0, math.cos(angle - current)) ** 2
            else:
                speed = 0.0
                if not driving:
                    self.steer[i] = current
            steer_cmd.append(float(self.steer[i]))
            drive_cmd.append(float(speed / WHEEL_R))
        self.pub_steer.publish(Float64MultiArray(data=steer_cmd))
        self.pub_drive.publish(Float64MultiArray(data=drive_cmd))
        self.integrate_odometry(dt, now)

    def integrate_odometry(self, dt, now):
        """Wheel odometry by least squares. Drifts on slippery ground, as it should."""
        a, b = [], []
        for c, r, s in zip(CORNERS, self.wheel_positions(), SIGNS):
            v = self.joints[f'{c}_wheel_joint'][1] * WHEEL_R
            th = self.joints[f'{c}_steer_joint'][0]
            slide = s * np.array([self.joints[f'{c}_xslide_joint'][1], self.joints[f'{c}_yslide_joint'][1]])
            a += [[1, 0, -r[1]], [0, 1, r[0]]]
            b += [v * math.cos(th) - slide[0], v * math.sin(th) - slide[1]]
        vx, vy, wz = np.linalg.lstsq(np.array(a, float), np.array(b), rcond=None)[0]
        yaw = self.odom[2] + wz * dt / 2
        self.odom += [(vx * math.cos(yaw) - vy * math.sin(yaw)) * dt,
                      (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt, wz * dt]
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        p = msg.pose.pose
        p.position.x, p.position.y = float(self.odom[0]), float(self.odom[1])
        p.orientation.z, p.orientation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = float(vx), float(vy)
        msg.twist.twist.angular.z = float(wz)
        self.pub_odom.publish(msg)
        t = TransformStamped(header=msg.header, child_frame_id='base_link')
        t.transform.translation.x, t.transform.translation.y = p.position.x, p.position.y
        t.transform.rotation = p.orientation
        self.tf.sendTransform(t)

    def publish_footprint(self):
        if not self.joints:
            return
        pos = self.wheel_positions()
        hx = max(abs(p[0]) for p in pos) + OUTER_PAD[0] / 2
        hy = max(abs(p[1]) for p in pos) + OUTER_PAD[1] / 2
        poly = Polygon(points=[Point32(x=float(sx * hx), y=float(sy * hy))
                               for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
        for p in self.pub_foot:
            p.publish(poly)


def main():
    rclpy.init()
    try:
        rclpy.spin(SwerveKinematics())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
