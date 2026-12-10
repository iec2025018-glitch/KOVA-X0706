#!/usr/bin/env python3
"""A8: range-dependent D435i depth noise. Started by spawn_masqiller.launch.py when sensor_noise != off
(launch arg depth_noise:=auto|true|false, parameters from the d435i block of config/masqiller_models/sensor_noise.yaml).

gz rgbd_camera can only add a CONSTANT depth sigma. The D435i stereo error grows with z^2:
    sigma(z) = k * z^2,   k = subpixel / (f_px * baseline)   (Intel 'Tuning depth cameras' whitepaper)
With the sim camera (640 px, hfov 87 deg -> f_px 337.2), baseline 50 mm, subpixel 0.08: k = 0.00474 1/m
(4.7 mm @1 m, 19 mm @2 m, 76 mm @4 m; datasheet bound RMS <= 2 % @2 m = 40 mm).

The node also drops pixels at random (dropout_p) and invalidates depth beyond max_range (D435i-like holes).
With `d435i.native_depth_noise: true` gz already adds a constant sigma_in to the input; the launch then passes
sigma_in and this node adds only sqrt(max(0, sigma(z)^2 - sigma_in^2)), so the output sigma is max(sigma_in, sigma(z))
(exact beyond z ~ 1.5 m). With native_depth_noise: false (sigma_in 0) the output follows sigma(z) at every range.

  ros2 run --prefix python3 ... or:  python3 depth_noise.py --ros-args -p use_sim_time:=true \
      -p in_topic:=/camera/depth/image_raw -p out_topic:=/camera/depth/image_noisy -p k:=0.00474
Consumers (Nav2 / terrain classifier) then subscribe to out_topic. Only 32FC1 (m) and 16UC1 (mm) are handled.
Point cloud (/camera/points) is NOT re-noised; rebuild it from out_topic with depth_image_proc if needed.
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthNoise(Node):
    def __init__(self):
        super().__init__('a8_depth_noise')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.k = p('k', 0.00474)                 # 1/m
        self.sigma0 = p('sigma0', 0.0)           # m, range-independent part
        self.sigma_in = p('sigma_in', 0.0)       # m, constant noise already in the input (gz native depth noise)
        self.dropout = p('dropout_p', 0.0)       # fraction of valid pixels set invalid
        self.max_range = p('max_range', 10.0)    # m
        self.rng = np.random.default_rng(p('seed', 0) or None)
        self.pub = self.create_publisher(Image, p('out_topic', '/camera/depth/image_noisy'), qos_profile_sensor_data)
        self.create_subscription(Image, p('in_topic', '/camera/depth/image_raw'), self.cb, qos_profile_sensor_data)

    def cb(self, m):
        if m.encoding == '32FC1':
            z = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(m.height, m.width).astype(np.float64)
        elif m.encoding == '16UC1':
            z = np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(m.height, m.width).astype(np.float64) * 1e-3
            z[z == 0] = np.nan
        else:
            self.get_logger().warning(f'unsupported encoding {m.encoding}', once=True)
            return
        ok = np.isfinite(z) & (z > 0)
        sd = np.hypot(self.sigma0, self.k * np.where(ok, z, 0.0) ** 2)
        if self.sigma_in > 0:
            sd = np.sqrt(np.maximum(sd ** 2 - self.sigma_in ** 2, 0.0))
        z = np.where(ok, z + self.rng.standard_normal(z.shape) * sd, z)
        bad = ok & ((z > self.max_range) | (self.rng.random(z.shape) < self.dropout) | (z <= 0))
        out = Image(header=m.header, height=m.height, width=m.width, encoding=m.encoding, is_bigendian=m.is_bigendian)
        if m.encoding == '32FC1':
            z[bad] = np.nan
            out.step = m.width * 4
            out.data = z.astype(np.float32).tobytes()
        else:
            z = np.where(bad | ~np.isfinite(z), 0, np.round(z * 1e3))
            out.step = m.width * 2
            out.data = np.clip(z, 0, 65535).astype(np.uint16).tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    n = DepthNoise()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
