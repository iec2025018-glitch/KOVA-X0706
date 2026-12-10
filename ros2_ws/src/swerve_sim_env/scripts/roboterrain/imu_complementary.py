#!/usr/bin/env python3
"""Complementary attitude filter: /imu/data (noisy gyro + accel) -> /imu/data_filtered (estimated orientation).

Why: Gazebo's IMU orientation is ground truth even with sensor_noise on (SDF has no orientation noise), so
anything reading /imu/data orientation (levelling, EKF) sees a perfect attitude the real robot never has.
This node replaces it with what a real 6-axis IMU pipeline produces: roll/pitch from gyro integration
corrected by the gravity direction (trusted only when |accel| is close to g), yaw from integrated gyro z
(it drifts, as on a real 6-axis unit). Works unchanged on the real robot.

Gyro bias: averaged over the first calib_s seconds if the robot is still (as real drivers do at start-up),
then tracked online by an integral term on the gravity error (Mahony-style, gain bias_ki).
Params: alpha_tau (s, accel correction time constant, default 1.0), accel_gate (fraction of g, 0.15),
        calib_s (2.0), bias_ki (0.02), in_topic, out_topic.
"""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

G = 9.80665


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class Comp(Node):
    def __init__(self):
        super().__init__('imu_complementary')
        self.tau = self.declare_parameter('alpha_tau', 1.0).value
        self.gate = self.declare_parameter('accel_gate', 0.15).value
        self.calib = self.declare_parameter('calib_s', 2.0).value
        self.ki = self.declare_parameter('bias_ki', 0.02).value
        tin = self.declare_parameter('in_topic', '/imu/data').value
        tout = self.declare_parameter('out_topic', '/imu/data_filtered').value
        self.pub = self.create_publisher(Imu, tout, 20)
        self.create_subscription(Imu, tin, self.on_imu, 50)
        self.r = self.p = self.y = 0.0
        self.t = None
        self.t0 = None
        self.b = [0.0, 0.0, 0.0]
        self.acc = [0.0, 0.0, 0.0, 0]

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
        ra, pa = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
        if self.t is None:                                   # initialise from gravity
            self.r, self.p, self.t, self.t0 = ra, pa, t, t
        dt = min(max(t - self.t, 0.0), 0.1)
        self.t = t
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        if t - self.t0 < self.calib:                         # start-up bias average while still
            if max(abs(v) for v in w) < 0.1:
                self.acc = [self.acc[0] + w[0], self.acc[1] + w[1], self.acc[2] + w[2], self.acc[3] + 1]
                n = self.acc[3]
                self.b = [self.acc[0] / n, self.acc[1] / n, self.acc[2] / n]
            self.r, self.p = ra, pa
        gx, gy, gz = w[0] - self.b[0], w[1] - self.b[1], w[2] - self.b[2]
        cr, sr = math.cos(self.r), math.sin(self.r)
        cp = math.cos(self.p)
        tp = math.tan(self.p) if abs(cp) > 1e-3 else 0.0
        # body rates -> Euler rates
        self.r += dt * (gx + sr * tp * gy + cr * tp * gz)
        self.p += dt * (cr * gy - sr * gz)
        self.y += dt * ((sr * gy + cr * gz) / cp if abs(cp) > 1e-3 else 0.0)
        if abs(math.sqrt(ax * ax + ay * ay + az * az) - G) < self.gate * G:
            a = dt / (self.tau + dt)
            er, ep = ra - self.r, pa - self.p
            self.r += a * er
            self.p += a * ep
            # integral term: a persistent gravity error means a gyro bias (body x ~ roll, body y ~ pitch)
            self.b[0] -= self.ki * er * dt
            self.b[1] -= self.ki * (cr * ep) * dt
        o = Imu()
        o.header = m.header
        o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w = quat_from_rpy(self.r, self.p, self.y)
        o.orientation_covariance = [3e-4, 0.0, 0.0, 0.0, 3e-4, 0.0, 0.0, 0.0, 1e-1]
        o.angular_velocity = m.angular_velocity
        o.angular_velocity_covariance = m.angular_velocity_covariance
        o.linear_acceleration = m.linear_acceleration
        o.linear_acceleration_covariance = m.linear_acceleration_covariance
        self.pub.publish(o)


def main():
    rclpy.init()
    rclpy.spin(Comp())


if __name__ == '__main__':
    main()
