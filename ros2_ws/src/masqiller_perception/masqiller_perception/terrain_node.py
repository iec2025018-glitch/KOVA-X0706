#!/usr/bin/env python3
"""Camera terrain-surface classifier (roadmap Stage E): what is the robot about to drive on, and its mu.

Subscribes  <image_topic> (sensor_msgs/Image, rgb8/bgr8), <camera_info_topic>; optional <depth_topic> (+ info)
Publishes   <prefix>/terrain_class      sensor_msgs/Image mono8, one pixel per patch (class id, 255 = unknown)
            <prefix>/terrain_grid       nav_msgs/OccupancyGrid in base_frame: class id per cell (-1 unknown)
            <prefix>/mu_grid            nav_msgs/OccupancyGrid: expected mu x 100 per cell (-1 unknown)
            <prefix>/mu_ahead           std_msgs/Float32: lowest corridor-row expected mu ahead (NaN = not seen)
            <prefix>/terrain_ahead      vision_msgs/Classification: class probabilities in the corridor ahead
            <prefix>/terrain_class/overlay  sensor_msgs/Image rgb8 (only while someone subscribes)
The camera pose comes from TF (base_frame <- image frame), so the same node runs on the rear camera
(image_topic:=/camera_rear/image_raw, grid_x_min:=-3.0 grid_x_max:=-0.5, prefix:=/perception/rear).
"""
import math
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Classification, ObjectHypothesis

from . import features as F
from .terrain_model import TerrainClassifier, load_classes


def quat_to_rot(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def img_to_rgb(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    ch = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
    a = a[:, :msg.width * ch].reshape(msg.height, msg.width, ch)[..., :3]
    return a[..., ::-1] if msg.encoding.startswith('bgr') else a


def depth_to_m(msg):
    if msg.encoding == '32FC1':
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
    else:                                                     # 16UC1, mm
        d = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000
        d = np.where(d > 0, d, np.nan)
    return d


class TerrainNode(Node):
    def __init__(self):
        super().__init__('terrain_classifier')
        share = get_package_share_directory('masqiller_perception')
        try:
            grip = get_package_share_directory('swerve_sim_env') + '/config/masqiller_models/grip_presets.yaml'
        except Exception:                                    # noqa: BLE001  (robot without the sim package)
            grip = ''
        p = self.declare_parameter
        self.image_topic = p('image_topic', '/camera/image_raw').value
        self.info_topic = p('camera_info_topic', '/camera/camera_info').value
        self.depth_topic = p('depth_topic', '').value
        self.depth_info_topic = p('depth_info_topic', '/camera/depth/camera_info').value
        self.depth_aligned = p('depth_aligned', False).value     # True: depth already in the colour pixel grid
        self.use_depth = bool(self.depth_topic)
        self.base_frame = p('base_frame', 'base_footprint').value
        self.camera_frame = p('camera_frame', '').value          # '' = header.frame_id of the image
        model_dir = p('model_dir', share + '/models').value
        model_name = p('model', 'terrain_rtrees_rgbd.yml.gz' if self.use_depth else 'terrain_rtrees_rgb.yml.gz').value
        classes_file = p('classes_file', share + '/config/terrain_classes.yaml').value
        grip_file = p('grip_presets_file', grip).value
        mu_source = p('mu_source', 'preset').value
        self.max_rate = p('max_rate', 10.0).value
        self.prefix = p('prefix', '/perception').value.rstrip('/')
        self.gx = (p('grid_x_min', 0.5).value, p('grid_x_max', 3.0).value)
        self.gy = p('grid_y_half', 1.0).value
        self.cell = p('grid_cell', 0.25).value
        self.cor_w = p('corridor_half_width', 0.4).value
        self.cor_x = (p('corridor_x_min', 0.5).value, p('corridor_x_max', 2.0).value)
        self.min_conf = p('min_confidence', 0.0).value
        cv2.setNumThreads(int(p('threads', 1).value))
        self.cls = load_classes(classes_file, grip_file, mu_source)
        self.clf = TerrainClassifier(f'{model_dir}/{model_name}', f'{model_dir}/terrain_model.json', self.use_depth,
                                     max_range=p('max_range', 6.0).value)
        self.get_logger().info(f'model {model_name} (scale {self.clf.scale}, patch {self.clf.full_p} px), '
                               f'mu ({mu_source}) ' + ', '.join(f'{n}={m:.2f}' for n, m in zip(self.cls['names'], self.cls['mu'])))
        self.xs = np.arange(self.gx[0] + self.cell / 2, self.gx[1], self.cell)
        self.ys = np.arange(-self.gy + self.cell / 2, self.gy, self.cell)
        self.tf_buf = Buffer()
        self.tf_l = TransformListener(self.tf_buf, self)
        self.K = self.Kd = None
        self.T = None
        self.depth = None
        self.last_t = 0.0
        self.stats = []
        self.cpu0 = (time.process_time(), time.monotonic())
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self.on_image, qos)
        if self.use_depth:
            self.create_subscription(Image, self.depth_topic, self.on_depth, qos)
            if not self.depth_aligned:
                self.create_subscription(CameraInfo, self.depth_info_topic, self.on_dinfo, qos_profile_sensor_data)
        pre = self.prefix
        self.pub_cls = self.create_publisher(Image, f'{pre}/terrain_class', 5)
        self.pub_ovl = self.create_publisher(Image, f'{pre}/terrain_class/overlay', 2)
        self.pub_grid = self.create_publisher(OccupancyGrid, f'{pre}/terrain_grid', 5)
        self.pub_mug = self.create_publisher(OccupancyGrid, f'{pre}/mu_grid', 5)
        self.pub_mu = self.create_publisher(Float32, f'{pre}/mu_ahead', 5)
        self.pub_ahead = self.create_publisher(Classification, f'{pre}/terrain_ahead', 5)
        self.get_logger().info(f'{self.image_topic} -> {pre}/*  (depth: {self.depth_topic or "off"})')

    # ------------------------------------------------------------------------------------------------
    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_dinfo(self, m):
        self.Kd = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_depth(self, m):
        self.depth = m

    def camera_pose(self, frame):
        if self.T is None:
            try:
                tf = self.tf_buf.lookup_transform(self.base_frame, frame, rclpy.time.Time())
            except Exception as e:                           # noqa: BLE001
                self.get_logger().warning(f'no TF {self.base_frame} <- {frame} yet: {e}', throttle_duration_sec=5.0)
                return None
            t = tf.transform.translation
            self.T = (quat_to_rot(tf.transform.rotation), np.array([t.x, t.y, t.z]))
            self.get_logger().info(f'camera {frame} in {self.base_frame}: t {np.round(self.T[1], 3).tolist()}')
        return self.T

    def depth_in_colour(self, shape):
        if self.depth is None:
            return None
        d = depth_to_m(self.depth)
        if self.depth_aligned:
            return d if d.shape == shape else cv2.resize(d, (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST)
        if self.Kd is None:
            return None
        fx, fy, cx, cy = self.K
        fxd, fyd, cxd, cyd = self.Kd
        u = (np.arange(shape[1], dtype=np.float32) - cx) * fxd / fx + cxd
        v = (np.arange(shape[0], dtype=np.float32) - cy) * fyd / fy + cyd
        uu, vv = np.meshgrid(u, v)
        return cv2.remap(d, uu, vv, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=float('nan'))

    def on_image(self, msg):
        now = time.monotonic()
        if self.K is None or now - self.last_t < 1.0 / self.max_rate:
            return
        T = self.camera_pose(self.camera_frame or msg.header.frame_id)
        if T is None:
            return
        self.last_t = now
        t0 = time.perf_counter()
        rgb = img_to_rgb(msg)
        R_bc, t_bc = T
        depth = self.depth_in_colour(rgb.shape[:2]) if self.use_depth else None
        res = self.clf.process(rgb, self.K, R_bc, t_bc, depth)
        probs, valid = res['probs'], res['valid']
        conf = probs.max(-1)
        cid = np.where(valid & (conf >= self.min_conf), probs.argmax(-1), 255).astype(np.uint8)
        # class image over the whole frame (rows above the ground = unknown)
        rows_top = res['r0'] // res['full_p']
        H, W = rgb.shape[0] // res['full_p'], cid.shape[1]
        full = np.full((H, W), 255, np.uint8)
        full[rows_top:rows_top + cid.shape[0]] = cid[:H - rows_top]
        out = Image(header=msg.header, height=H, width=W, encoding='mono8', step=W)
        out.data = full.tobytes()
        self.pub_cls.publish(out)
        # base-frame grid
        gp, known = TerrainClassifier.grid_lookup(res, rgb.shape, self.K, R_bc, t_bc, self.xs, self.ys)
        mu_e = gp @ self.cls['mu']
        gcls = np.where(known, gp.argmax(-1), -1)
        self.pub_grid.publish(self.grid_msg(msg.header.stamp, gcls))
        self.pub_mug.publish(self.grid_msg(msg.header.stamp, np.where(known, np.round(mu_e * 100), -1)))
        # corridor ahead: lowest row-average expected mu, and the mean class distribution
        cor = known & (np.abs(self.ys)[None, :] < self.cor_w) & \
            (self.xs[:, None] >= self.cor_x[0]) & (self.xs[:, None] <= self.cor_x[1])
        mu_ahead = float('nan')
        cl = Classification(header=msg.header)
        cl.header.frame_id = self.base_frame
        if cor.any():
            rows = [mu_e[i][cor[i]].mean() for i in range(len(self.xs)) if cor[i].any()]
            mu_ahead = float(min(rows))
            pm = gp[cor].mean(0)
            for k in np.argsort(-pm):
                if pm[k] > 0.01:
                    cl.results.append(ObjectHypothesis(class_id=self.cls['names'][k], score=float(pm[k])))
        self.pub_mu.publish(Float32(data=mu_ahead))
        self.pub_ahead.publish(cl)
        if self.pub_ovl.get_subscription_count() > 0:
            self.publish_overlay(msg, rgb, full, res['full_p'])
        dt = time.perf_counter() - t0
        self.stats.append(dt)
        if len(self.stats) >= 50:
            cpu = (time.process_time() - self.cpu0[0]) / max(1e-6, time.monotonic() - self.cpu0[1])
            a = np.array(self.stats) * 1000
            self.get_logger().info(f'process {a.mean():.1f} ms mean / {np.percentile(a, 95):.1f} ms p95, '
                                   f'CPU {cpu * 100:.0f} % of one core, mu_ahead {mu_ahead:.2f}')
            self.stats, self.cpu0 = [], (time.process_time(), time.monotonic())

    def grid_msg(self, stamp, vals):
        g = OccupancyGrid()
        g.header.stamp = stamp
        g.header.frame_id = self.base_frame
        g.info.resolution = float(self.cell)
        g.info.width, g.info.height = len(self.xs), len(self.ys)
        g.info.origin.position.x = float(self.xs[0] - self.cell / 2)
        g.info.origin.position.y = float(self.ys[0] - self.cell / 2)
        g.info.origin.orientation.w = 1.0
        g.data = np.asarray(vals, np.int8).T.ravel().tolist()     # row-major in y, x fastest
        return g

    def publish_overlay(self, msg, rgb, full, P):
        col = np.vstack([self.cls['colours'], np.zeros((256 - len(self.cls['colours']), 3), np.uint8)])
        lut = cv2.resize(col[full], (full.shape[1] * P, full.shape[0] * P), interpolation=cv2.INTER_NEAREST)
        h, w = min(lut.shape[0], rgb.shape[0]), min(lut.shape[1], rgb.shape[1])
        o = rgb.copy()
        m = np.repeat(full, P, 0).repeat(P, 1)[:h, :w] < 255
        o[:h, :w][m] = (0.55 * o[:h, :w][m] + 0.45 * lut[:h, :w][m]).astype(np.uint8)
        out = Image(header=msg.header, height=o.shape[0], width=o.shape[1], encoding='rgb8', step=o.shape[1] * 3)
        out.data = o.tobytes()
        self.pub_ovl.publish(out)


def main():
    rclpy.init()
    n = TerrainNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
