#!/usr/bin/env python3
"""Opt-in software vibration filter for IMU topics: <topic> -> <topic>/filtered_vib.
2nd-order Butterworth low-pass (cutoff_hz) plus, with notch:=true, a notch that follows the drive-motor frequency
(mean wheel speed * 19 / 2pi). Adds delay (~11 ms at 20 Hz): check the control loop before using it there."""
import math


class Biquad:
    """Direct Form I: the state is past inputs / outputs, so a coefficient change cannot jolt a signal that
    carries gravity (9.8)."""

    def __init__(self):
        self.h = None

    def step(self, x, b, a):
        if self.h is None:                      # start settled: no jump from zero
            self.h = (x, x, x, x)
        x1, x2, y1, y2 = self.h
        y = b[0] * x + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        self.h = (x, x1, y, y1)
        return y


def lowpass(fc, fs):
    k = math.tan(math.pi * min(fc, 0.45 * fs) / fs)
    n = 1 / (1 + math.sqrt(2) * k + k * k)
    b0 = k * k * n
    return (b0, 2 * b0, b0), (1.0, 2 * (k * k - 1) * n, (1 - math.sqrt(2) * k + k * k) * n)


def notch(f0, fs, q=3.0):
    w = 2 * math.pi * f0 / fs
    al = math.sin(w) / (2 * q)
    n = 1 / (1 + al)
    return (n, -2 * math.cos(w) * n, n), (1.0, -2 * math.cos(w) * n, (1 - al) * n)


class ImuFilter:
    def __init__(self, cutoff=20.0, use_notch=False):
        self.cutoff, self.use_notch = cutoff, use_notch
        self.lp = [Biquad() for _ in range(6)]
        self.nt = [Biquad() for _ in range(6)]

    def step(self, x6, fs, motor_hz=0.0):
        out = []
        for i, x in enumerate(x6):
            if self.use_notch and 5.0 < motor_hz < 0.45 * fs:
                x = self.nt[i].step(x, *notch(motor_hz, fs))
            out.append(self.lp[i].step(x, *lowpass(self.cutoff, fs)))
        return out


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data as Q
    from sensor_msgs.msg import Imu, JointState

    class N(Node):
        def __init__(s):
            super().__init__('vib_filter')
            P = lambda k, d: s.declare_parameter(k, d).value
            topics = P('topics', ['/imu/a/data/vib', '/imu/b/data/vib', '/imu/c/data/vib'])
            cut, nt = P('cutoff_hz', 20.0), P('notch', False)
            s.fs = P('rate_hz', 200.0)          # nominal IMU rate (stamps jitter by a physics step)
            s.motor_hz = 0.0
            s.create_subscription(JointState, '/joint_states', s.js, 20)
            for t in topics:
                s.relay(t, ImuFilter(cut, nt))

        def js(s, m):
            w = [abs(v) for n, v in zip(m.name, m.velocity) if n.endswith('_wheel_joint')]
            s.motor_hz = sum(w) / len(w) * 19 / (2 * math.pi) if w else 0.0

        def relay(s, topic, filt):
            pub = s.create_publisher(Imu, topic + '/filtered_vib', 20)   # reliable: any subscriber QoS matches

            def cb(m):
                a, g = m.linear_acceleration, m.angular_velocity
                y = filt.step([a.x, a.y, a.z, g.x, g.y, g.z], s.fs, s.motor_hz)
                a.x, a.y, a.z, g.x, g.y, g.z = y
                pub.publish(m)
            s.create_subscription(Imu, topic, cb, Q)

    rclpy.init()
    try:
        rclpy.spin(N())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
