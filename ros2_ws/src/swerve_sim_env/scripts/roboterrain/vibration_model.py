#!/usr/bin/env python3
"""Opt-in motor / stepper / road vibration on top of the sim sensors (default: not started, nothing changes).

Publishes <topic>/vib beside the clean topic. EVERY amplitude is an ESTIMATE (no hardware): replace with a
recording from the built rover. Terrain bumps are already in the physics; this adds what physics does not have.
  drive motors: fundamental = wheel rad/s * 19 / 2pi (rotor unbalance, ~ speed^2) + gear mesh (x10 teeth, assumed)
  steppers:     full-step frequency while a steer / lift / width joint moves
  road grain:   random shaking proportional to wheel speed
IMU samples are taken at the message stamp, so content above half the rate aliases, as on a real part.
Chip filter corner (accel 145 Hz, gyro 47 Hz = BMI088 400 Hz settings, check the datasheet) is applied first.
"""
import math
import numpy as np

# medium level, at the IMU on a RIGID mount: peak accel [m/s^2] and peak angular rate [rad/s]
LEVELS = {'off': 0.0, 'low': 0.4, 'medium': 1.0, 'high': 3.0}
MOTOR_A, MOTOR_G, MOTOR_F = 0.25, 0.010, 57.0     # per motor at 57 Hz (= 0.75 m/s)
STEP_A, STEP_G = 0.30, 0.008                      # per moving stepper
ROAD_A, ROAD_G, ROAD_V = 0.60, 0.12, 0.5          # rms at 0.5 m/s
GEAR, TEETH = 19.0, 10.0
WHEEL_R = 0.040


def mount_gain(f, fn, zeta=0.15):
    """Transmissibility of a soft mount with natural frequency fn (0 = rigid)."""
    if fn <= 0:
        return 1.0
    r = f / fn
    return math.sqrt((1 + (2 * zeta * r) ** 2) / ((1 - r * r) ** 2 + (2 * zeta * r) ** 2))


def chip_gain(f, bw):
    return 1.0 / math.sqrt(1 + (f / bw) ** 2)


class Vibration:
    def __init__(self, level='medium', mount_fn=0.0, seed=1):
        self.k = LEVELS[level]
        self.fn = mount_fn
        self.rng = np.random.default_rng(seed)
        self.phase = self.rng.uniform(0, 2 * math.pi, (32, 6))
        self.wheel = [0.0] * 4
        self.stepper = []          # full-step frequencies of the joints now moving
        self.road = np.zeros((2, 6))

    def set_joints(self, names, vel):
        v = dict(zip(names, vel))
        self.wheel = [abs(v.get(f'{c}_wheel_joint', 0.0)) for c in ('front_left', 'front_right', 'rear_left', 'rear_right')]
        s = []
        for n, x in v.items():
            if n.endswith('_steer_joint') and abs(x) > 0.05:
                s.append(abs(x) * 3 * 200 / (2 * math.pi))
            elif n.endswith('_lift_joint') and abs(x) > 0.001:
                s.append(abs(x) / 0.002 * 200)
            elif n == 'width_left_joint' and abs(x) > 0.002:      # one motor drives both arms
                s.append(abs(x) / 0.040 * 200)
        self.stepper = s

    def tones(self):
        """[(frequency Hz, accel peak, gyro peak, phase row)]"""
        out = []
        for i, w in enumerate(self.wheel):
            f = w * GEAR / (2 * math.pi)
            if f < 1.0:
                continue
            q = (f / MOTOR_F) ** 2
            out.append((f, MOTOR_A * q, MOTOR_G * q, i))
            out.append((f * TEETH, 0.5 * MOTOR_A * q, 0.5 * MOTOR_G * q, 4 + i))
        for i, f in enumerate(self.stepper[:9]):
            out.append((f, STEP_A, STEP_G, 8 + i))
        return out

    def imu(self, t, dt):
        """-> (accel xyz, gyro xyz) to add at time t."""
        a, g = np.zeros(3), np.zeros(3)
        if self.k == 0:
            return a, g
        axis = np.array([0.5, 0.7, 1.0])      # share per axis (assumed)
        for f, A, G, row in self.tones():
            s = np.sin(2 * math.pi * f * t + self.phase[row])
            m = mount_gain(f, self.fn)
            a += A * m * chip_gain(f, 145.0) * axis * s[:3]
            g += G * m * chip_gain(f, 47.0) * axis * s[3:]
        v = sum(self.wheel) / 4 * WHEEL_R
        # road grain: ~15-35 Hz band = difference of two one-pole filters of white noise
        x = self.rng.standard_normal(6)
        for j, fc in enumerate((35.0, 15.0)):
            al = math.exp(-2 * math.pi * fc * max(dt, 1e-4))
            self.road[j] = al * self.road[j] + math.sqrt(1 - al * al) * x
        band = (self.road[0] - self.road[1]) * (v / ROAD_V) * mount_gain(25.0, self.fn)
        a += ROAD_A * band[:3]
        g += ROAD_G * band[3:]
        return a * self.k, g * self.k

    def angular_rate_rms(self):
        """camera / lidar see the frame shaking (rigid mount): (rms rad/s, dominant Hz)."""
        v = sum(self.wheel) / 4 * WHEEL_R
        parts = [(G / math.sqrt(2), f) for f, _, G, _ in self.tones()] + [(ROAD_G * v / ROAD_V, 25.0)]
        rms = math.sqrt(sum((p * mount_gain(f, self.fn)) ** 2 for p, f in parts)) * self.k
        f_dom = max(parts, key=lambda p: p[0])[1] if parts else 25.0
        return rms, f_dom

    def blur_px(self, fx, exposure):
        return fx * self.angular_rate_rms()[0] * math.sqrt(2) * exposure

    def angle_rms(self):
        rms, f = self.angular_rate_rms()
        return rms / (2 * math.pi * f)


def blur(img, px, steps=21):
    """vertical motion blur of length px (may be below 1): average of the image slid over [-px/2, +px/2]."""
    half = int(math.ceil(px / 2)) + 1
    ker = np.zeros(2 * half + 1, np.float32)
    for d in np.linspace(-px / 2, px / 2, steps):
        i = math.floor(d)
        ker[half + i] += 1 - (d - i)
        ker[half + i + 1] += d - i
    import cv2
    return cv2.filter2D(img, -1, (ker / ker.sum())[:, None])


def shake_cloud(data, step, off, ang):
    """rotate every point by the small angles ang; step / off in BYTES (the L2 cloud has 18-byte points)."""
    raw = np.frombuffer(data, np.uint8).reshape(-1, step).copy()
    p = np.stack([raw[:, o:o + 4].copy().view(np.float32)[:, 0] for o in off], 1)
    ok = np.isfinite(p).all(1)
    p[ok] += np.cross(np.asarray(ang, np.float32), p[ok])
    for i, o in enumerate(off):
        raw[ok, o:o + 4] = p[ok, i:i + 1].copy().view(np.uint8)
    return raw


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data as Q
    from sensor_msgs.msg import Image, Imu, JointState, LaserScan, PointCloud2

    class N(Node):
        def __init__(s):
            super().__init__('vibration_model')
            P = lambda k, d: s.declare_parameter(k, d).value
            s.v = Vibration(P('level', 'medium'), P('mount_fn', 0.0), P('seed', 1))
            s.exposure = P('exposure_s', 0.010)
            s.fx = P('fx', 446.9)
            s.last = {}
            s.create_subscription(JointState, '/joint_states', lambda m: s.v.set_joints(m.name, m.velocity), 20)
            for t in ('/imu/data', '/imu/a/data', '/imu/b/data', '/imu/c/data'):
                s.relay(Imu, t, s.imu)
            for t in ('/camera/image_raw', '/camera_rear/image_raw'):
                s.relay(Image, t, s.image)
            s.relay(PointCloud2, '/lidar/points', s.cloud)
            for c in ('fl', 'fr', 'bl', 'br'):
                for k in ('obstacle', 'cliff', 'side'):
                    s.relay(LaserScan, f'/tof/{c}_{k}', s.scan)

        def relay(s, typ, topic, fn):
            pub = s.create_publisher(typ, topic + '/vib', 10)   # reliable: imu_fusion / imu_complementary subscribe reliably
            s.create_subscription(typ, topic, lambda m: (fn(topic, m), pub.publish(m)), Q)

        def imu(s, topic, m):
            t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            dt = t - s.last.get(topic, t - 0.005)
            s.last[topic] = t
            a, g = s.v.imu(t, dt)          # same rigid plate: common to all three IMUs
            for obj, d in ((m.linear_acceleration, a), (m.angular_velocity, g)):
                obj.x += float(d[0]); obj.y += float(d[1]); obj.z += float(d[2])

        def image(s, topic, m):
            px = s.v.blur_px(s.fx, s.exposure)
            if px < 0.05 or m.encoding not in ('rgb8', 'bgr8'):
                return
            m.data = blur(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), px).tobytes()

        def cloud(s, topic, m):
            th = s.v.angle_rms()
            if th > 0:
                off = {f.name: f.offset for f in m.fields}
                m.data = shake_cloud(m.data, m.point_step, [off['x'], off['y'], off['z']], s.v.rng.normal(0, th, 3)).tobytes()

        def scan(s, topic, m):
            th = s.v.angle_rms()
            if th > 0:
                m.ranges = [float(r * (1 + s.v.rng.normal(0, th))) if math.isfinite(r) else r for r in m.ranges]

    rclpy.init()
    try:
        rclpy.spin(N())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
