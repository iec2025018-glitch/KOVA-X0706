#!/usr/bin/env python3
"""VL53L1X-style output for the sim corner ToF sensors: one distance per sensor = minimum over its cone.

Each sim ToF is a gz gpu_lidar with a 5x5 ray grid over 27 deg. ros_gz_bridge turns a gz LaserScan into a ROS
LaserScan from the MIDDLE ROW only, so a target seen by the other rows was lost. The real VL53L1X reports one
distance for its whole cone (the nearest strong return), which the sensor board firmware copies into all 5
ranges of its LaserScan (masqiller_hardware/firmware/sensor_board). This node does the same in sim:

Subscribes : <prefix>/<name>/points (sensor_msgs/PointCloud2, the full gz grid, bridged from gz <topic>/points)
Publishes  : <prefix>/<name> (sensor_msgs/LaserScan, frame = the cloud's frame, 5 ranges all = cone minimum,
             angle_min/max -0.2356/+0.2356, range_min/max 0.04/4.0, as the firmware)
Range of a ray = |p| (signed by p.x: the cone is +-13.5 deg about +x, so x < 0 only for gz's -inf "too close").
Value      : min over rays with range_min <= r <= range_max (returns under range_min are ignored);
             no valid return -> +inf (REP-117 "no target"; a cliff), only too-close returns -> -inf.
Noise      : optional gaussian N(mean, sd) added once to the single output (per sensor role, from sensor_noise.yaml
             via the launch). gz per-ray noise would bias a minimum over 25 rays low by ~2 sd, so the launch
             leaves the gz ToF noise off when this node runs.
"""
import math
import random

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2

DEFAULT = [f'{c}_{r}' for c in ('fl', 'fr', 'bl', 'br') for r in ('obstacle', 'cliff')]


def cloud_xyz(m):
    """PointCloud2 -> (N, 3) float64 of x, y, z (FLOAT32 fields, any point_step)."""
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    if n == 0 or not all(k in off for k in 'xyz'):
        return np.zeros((0, 3))
    dt = np.dtype({'names': list('xyz'), 'formats': ['<f4'] * 3, 'offsets': [off[k] for k in 'xyz'],
                   'itemsize': m.point_step})
    a = np.frombuffer(bytes(m.data), dtype=dt, count=n)
    return np.stack([a['x'], a['y'], a['z']], axis=-1).astype(np.float64)


class TofConeMin(Node):
    def __init__(self):
        super().__init__('tof_cone_min')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.prefix = p('topic_prefix', '/tof').rstrip('/')
        self.rmin = p('range_min', 0.04)
        self.rmax = p('range_max', 4.0)
        self.amin, self.amax, self.ainc = p('angle_min', -0.2356), p('angle_max', 0.2356), p('angle_increment', 0.1178)
        self.n_out = int(p('ranges_out', 5))
        self.scan_time = p('scan_time', 1.0 / 30.0)
        # noise per role (name suffix): [mean, stddev] in m; [0, 0] = none
        self.noise = {'obstacle': list(p('noise_obstacle', [0.0, 0.0])), 'cliff': list(p('noise_cliff', [0.0, 0.0]))}
        seed = int(p('seed', 0))
        self.rng = random.Random(seed if seed else None)
        self.pubs = {}
        for name in p('sensors', DEFAULT):
            topic = f'{self.prefix}/{name}'
            self.pubs[name] = self.create_publisher(LaserScan, topic, 10)
            self.create_subscription(PointCloud2, topic + '/points', lambda m, n=name: self.on_cloud(m, n),
                                     qos_profile_sensor_data)
        nz = {k: v for k, v in self.noise.items() if v[1] > 0 or v[0] != 0}
        self.get_logger().info(f'{len(self.pubs)} ToF cone-min outputs ({self.rmin}..{self.rmax} m)'
                               + (f', noise {nz}' if nz else ''))

    def cone_min(self, xyz):
        with np.errstate(invalid='ignore'):
            r = np.linalg.norm(xyz, axis=1)
            r = np.where(xyz[:, 0] < 0, -r, r)        # gz -inf (below its min range) -> -inf, not +inf
            r = np.where(np.isinf(xyz[:, 0]), xyz[:, 0], r)   # +-inf * 0 = nan in y/z of the centre ray
        valid = np.isfinite(r) & (r >= self.rmin) & (r <= self.rmax)
        if valid.any():
            return float(r[valid].min())
        too_close = (r < self.rmin) & ~np.isnan(r)
        return -math.inf if too_close.any() else math.inf

    def on_cloud(self, m, name):
        r = self.cone_min(cloud_xyz(m))
        mean, sd = self.noise['cliff' if name.endswith(('cliff', 'side')) else 'obstacle']
        if math.isfinite(r) and (sd > 0 or mean != 0):
            r = r + mean + (self.rng.gauss(0.0, sd) if sd > 0 else 0.0)
            if r < self.rmin:
                r = -math.inf
            elif r > self.rmax:
                r = math.inf
        out = LaserScan()
        out.header = m.header
        out.angle_min, out.angle_max, out.angle_increment = self.amin, self.amax, self.ainc
        out.time_increment, out.scan_time = 0.0, self.scan_time
        out.range_min, out.range_max = self.rmin, self.rmax
        out.ranges = [r] * self.n_out
        self.pubs[name].publish(out)


def main():
    rclpy.init()
    n = TofConeMin()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
