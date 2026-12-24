#!/usr/bin/env python3
"""PointCloud2 height band -> LaserScan (drop-in stand-in for pointcloud_to_laserscan).

Subscribes : cloud_in (sensor_msgs/PointCloud2)   remap e.g. cloud_in:=/lidar/points
Publishes  : scan     (sensor_msgs/LaserScan)     remap e.g. scan:=/scan

Same parameter names and meaning as pointcloud_to_laserscan_node, so the official package can replace this
node by changing only the executable in the launch file:
  target_frame        frame the cloud is transformed into and the scan is published in ('' = cloud frame)
  transform_tolerance  accepted for compatibility (this node never blocks: stamp, else latest, else last good TF)
  min_height, max_height   height band in target_frame (m)
  angle_min, angle_max, angle_increment   (rad)
  scan_time            s, written into the message
  range_min, range_max (m), horizontal distance in target_frame
  use_inf              true: empty bins are +inf; false: range_max + inf_epsilon
  inf_epsilon
  queue_size
Extra (not in pointcloud_to_laserscan, default off): self_filter_box [xmin, xmax, ymin, ymax] in target_frame,
points inside are the robot itself and are dropped. With the official package use range_min (or a body filter).
  self_filter_width_joints [left, right] (24 Dec, default off): the box is the one at width offset 0 and its y edges
  follow the measured width joints (/joint_states; the widest, self_filter_width_max, until they arrive), so the
  arms / wheels of an inverted L2's own robot never reach /scan at any width (lift: a 2D box, all heights).

Vectorised with numpy (one pass over the cloud): ~1 ms for the 11.5k-point L2 cloud.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

_NP = {PointField.FLOAT32: np.float32, PointField.FLOAT64: np.float64}


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CloudToScan(Node):
    def __init__(self):
        super().__init__('pointcloud_to_laserscan')
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.target_frame = p('target_frame', '')
        self.tol = p('transform_tolerance', 0.01)
        self.min_h = p('min_height', -1e9)
        self.max_h = p('max_height', 1e9)
        self.a_min = p('angle_min', -math.pi)
        self.a_max = p('angle_max', math.pi)
        self.a_inc = p('angle_increment', math.pi / 180.0)
        self.scan_time = p('scan_time', 1.0 / 30.0)
        self.r_min = p('range_min', 0.0)
        self.r_max = p('range_max', 1e9)
        self.use_inf = p('use_inf', True)
        self.inf_eps = p('inf_epsilon', 1.0)
        qs = p('queue_size', 5)
        self.box = list(p('self_filter_box', [0.0, 0.0, 0.0, 0.0]))
        self.box_joints = [j for j in p('self_filter_width_joints', ['']) if j]
        self.box_wmax = p('self_filter_width_max', 0.108)
        self.box_ymin = p('self_filter_min_half_width', 0.33)     # fixed chassis + 3 cm (rig: 0.294 m at width -0.12)
        self.box_w = None
        if self.box_joints:
            from sensor_msgs.msg import JointState
            self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.n = int(math.ceil((self.a_max - self.a_min) / self.a_inc))
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.dtype_cache = None
        self.last_tf = None
        self.pub = self.create_publisher(LaserScan, 'scan', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                                                       history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(PointCloud2, 'cloud_in', self.on_cloud,
                                 QoSProfile(depth=qs, reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST))

    def xyz(self, m):
        key = (tuple((f.name, f.offset, f.datatype) for f in m.fields), m.point_step, m.is_bigendian)
        if self.dtype_cache is None or self.dtype_cache[0] != key:
            f = {fl.name: fl for fl in m.fields}
            if not all(k in f for k in 'xyz'):
                raise ValueError('cloud has no x/y/z fields')
            en = '>' if m.is_bigendian else '<'
            dt = np.dtype({'names': ['x', 'y', 'z'],
                           'formats': [np.dtype(_NP[f[k].datatype]).newbyteorder(en) for k in 'xyz'],
                           'offsets': [f[k].offset for k in 'xyz'], 'itemsize': m.point_step})
            self.dtype_cache = (key, dt)
        dt = self.dtype_cache[1]
        n = m.width * m.height
        if m.row_step == m.width * m.point_step:
            a = np.frombuffer(m.data, dtype=dt, count=n)
        else:   # padded rows
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.row_step)[:, :m.width * m.point_step]
            a = np.frombuffer(raw.tobytes(), dtype=dt, count=n)
        return np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)

    def transform(self, m):
        src = m.header.frame_id
        if not self.target_frame or self.target_frame == src:
            return np.eye(3), np.zeros(3), src
        tf, errs = None, []
        # at the cloud stamp (exact for a moving target frame), then the latest transform (exact for a rigid
        # sensor mount), then the last good one (< 1 s old). No blocking waits: this runs in the callback.
        for t in (Time.from_msg(m.header.stamp), Time()):
            try:
                tf = self.tf_buf.lookup_transform(self.target_frame, src, t)
                break
            except Exception as e:
                errs.append(str(e).split('\n')[0][:160])
        now = self.get_clock().now()
        if tf is not None:
            self.last_tf = (now, tf)
        elif self.last_tf is not None and (now - self.last_tf[0]).nanoseconds < 1e9:
            tf = self.last_tf[1]
        else:
            self.get_logger().warning(f'TF {src} -> {self.target_frame}: {errs}', throttle_duration_sec=5.0)
            return None
        t = tf.transform.translation
        return quat_to_mat(tf.transform.rotation), np.array([t.x, t.y, t.z]), self.target_frame

    def on_js(self, m):
        try:
            self.box_w = tuple(m.position[m.name.index(j)] for j in self.box_joints[:2])
        except (ValueError, IndexError):
            pass

    def on_cloud(self, m):
        tr = self.transform(m)
        if tr is None:
            return
        R, t, frame = tr
        pts = self.xyz(m)
        pts = pts[np.isfinite(pts).all(axis=1)]
        pts = pts @ R.T + t
        z = pts[:, 2]
        keep = (z >= self.min_h) & (z <= self.max_h)
        if self.box[1] > self.box[0]:
            y0, y1 = self.box[2], self.box[3]
            if self.box_joints:
                wl, wr = self.box_w if self.box_w is not None else (self.box_wmax, self.box_wmax)
                y0, y1 = min(y0 - wr, -self.box_ymin), max(y1 + wl, self.box_ymin)
            keep &= ~((pts[:, 0] >= self.box[0]) & (pts[:, 0] <= self.box[1]) &
                      (pts[:, 1] >= y0) & (pts[:, 1] <= y1))
        pts = pts[keep]
        r = np.hypot(pts[:, 0], pts[:, 1])
        a = np.arctan2(pts[:, 1], pts[:, 0])
        keep = (r >= self.r_min) & (r <= self.r_max) & (a >= self.a_min) & (a <= self.a_max)
        r, a = r[keep], a[keep]
        idx = np.minimum(((a - self.a_min) / self.a_inc).astype(np.int64), self.n - 1)
        fill = math.inf if self.use_inf else self.r_max + self.inf_eps
        ranges = np.full(self.n, np.inf)
        np.minimum.at(ranges, idx, r)
        ranges[np.isinf(ranges)] = fill
        s = LaserScan()
        s.header.stamp = m.header.stamp
        s.header.frame_id = frame
        s.angle_min, s.angle_max, s.angle_increment = float(self.a_min), float(self.a_max), float(self.a_inc)
        s.time_increment = 0.0
        s.scan_time = float(self.scan_time)
        s.range_min, s.range_max = float(self.r_min), float(self.r_max)
        s.ranges = ranges.astype(np.float32).tolist()
        self.pub.publish(s)


def main():
    rclpy.init()
    n = CloudToScan()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
