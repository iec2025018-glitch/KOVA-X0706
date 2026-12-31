#!/usr/bin/env python3
"""Opt-in object recognition: name what the front camera sees and stop / slow for people, animals and vehicles.

It sits in the velocity chain: cmd_in (what the driver would have received) -> cmd_out (what the driver receives).
It only reduces commands. Started by spawn_masqiller.launch.py object_safety:=true (default false).

Subscribes  /camera/image_raw, /camera/camera_info, /camera/depth/image_raw, /camera/depth/camera_info,
            /joint_states (track width), cmd_in (Twist)
Publishes   cmd_out (Twist), /perception/objects (String JSON: objects, speed limit, reason),
            /perception/objects/image (only while someone subscribes)
Decision    living: stop and wait; vehicle / robot: slow, then stop; grass: never stops it; other things: size from the
            depth camera -> roll_over | straddle | blocked (blocked and close: stop forward motion).
Model       model_path (default env MASQ_OBJECT_MODEL, else ~/masqiller_models/open_vocab/masq_yoloe_s.onnx [made by
            tools/make_open_vocab_model.sh, needs onnxruntime in ~/.venvs/masq_det], else the COCO model fetched by
            tools/fetch_object_model.sh). No model = commands pass through unchanged, with a warning.
"""
import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
import tf2_ros

from masqiller_perception import objects_core as oc

OPEN_MODEL = os.path.expanduser('~/masqiller_models/open_vocab/masq_yoloe_s.onnx')
COCO_MODEL = os.path.expanduser('~/masqiller_models/coco_detector/yolox_tiny.onnx')


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class ObjectSafety(Node):
    def __init__(self):
        super().__init__('object_safety')
        p = self.declare_parameter
        self.p = {k: p(k, v).value for k, v in oc.DEFAULTS.items()}
        self.rate = p('max_rate', 5.0).value
        self.hold_s = p('hold_s', 1.5).value
        self.base = p('base_frame', 'base_link').value
        self.half_base = p('half_width_home_m', 0.238).value      # half width at width joint 0
        model = p('model_path', os.environ.get('MASQ_OBJECT_MODEL', '')).value
        self.det = None
        for path in ([model] if model else [OPEN_MODEL, COCO_MODEL]):
            try:
                self.det = oc.load_detector(path)
                self.get_logger().info(f'detector: {type(self.det).__name__} {path}')
                break
            except Exception as e:
                self.get_logger().warning(f'cannot load {path}: {e!r}')
        if self.det is None:
            self.get_logger().warning('no detector: commands pass through UNCHANGED')
        self.lift = 0.0
        cv2.setNumThreads(2)
        self.q = 0.0
        self.info = self.dinfo = self.depth = self.img = None
        self.new = threading.Event()
        self.lock = threading.Lock()
        self.hold = oc.Hold(self.hold_s, p('close_m', 1.0).value, p('back_off_m', 0.3).value)
        self.stop = threading.Event()
        self.thread = None
        self.last_cmd, self.t_cmd = Twist(), 0.0
        self.tf_buf = tf2_ros.Buffer()
        self.tf = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(Twist, p('cmd_out', '/cmd_vel_objects').value, 10)
        self.pub_obj = self.create_publisher(String, '/perception/objects', 10)
        self.pub_img = self.create_publisher(Image, '/perception/objects/image', 1)
        self.create_subscription(Twist, p('cmd_in', '/cmd_vel').value, self.on_cmd, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', lambda m: setattr(self, 'info', m),
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(self, 'dinfo', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(self, 'depth', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        if self.det:
            self.thread = threading.Thread(target=self.work, daemon=True)
            self.thread.start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        q = [m.position[i] for i, n in enumerate(m.name) if n.startswith('width_') and i < len(m.position)]
        if q:
            self.q = sum(q) / len(q)
        h = [m.position[i] for i, n in enumerate(m.name) if n.endswith('_lift_joint') and i < len(m.position)]
        if h:
            self.lift = sum(h) / len(h)

    def on_image(self, m):
        self.img = m
        self.new.set()

    # ------------------------------------------------------------------ velocity chain
    def filtered(self, m):
        out = Twist()
        with self.lock:
            lim = self.hold.limit
        out.linear.x, out.linear.y, out.angular.z = oc.filter_twist(m.linear.x, m.linear.y, m.angular.z, lim)
        return out

    def on_cmd(self, m):
        t = self.now()
        if m.linear.x < -0.02:          # backing off opens a latched close stop
            with self.lock:
                self.hold.reversed_by(-m.linear.x * min(max(t - self.t_cmd, 0.0), 0.2))
        self.last_cmd, self.t_cmd = m, t
        self.pub.publish(self.filtered(m))

    # ------------------------------------------------------------------ detection thread
    def work(self):
        while rclpy.ok() and not self.stop.is_set():
            if not self.new.wait(0.5):
                with self.lock:
                    held = self.hold.limit is not None
                if held:       # camera silent while stopped / slowed: stay so, never release blind
                    self.get_logger().warning(f'camera silent, keeping the limit ({self.hold.reason})',
                                              throttle_duration_sec=5.0)
                continue
            self.new.clear()
            t0 = time.monotonic()
            try:
                self.process(self.img)
            except Exception as e:      # a bad frame must not end recognition for the whole run
                self.get_logger().warning(f'frame failed: {e!r}', throttle_duration_sec=5.0)
            time.sleep(max(0.0, 1.0 / self.rate - (time.monotonic() - t0)))

    def process(self, m):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        bgr = a[:, :, ::-1].copy() if m.encoding == 'rgb8' else a.copy()
        dets = self.det(bgr)
        objs = [self.locate(d, m) for d in dets]
        lim, why = oc.decide(objs, self.half_base + self.q, self.p, self.lift)
        t = self.now()
        near = [o['x'] for o in objs if o.get('verdict') in ('stop', 'blocked') and o['x'] is not None]
        with self.lock:
            was = self.hold.limit
            cur = self.hold.update(lim, why, min(near) if near else None, t)
            reason = self.hold.reason
        if cur != was:
            self.get_logger().info(f'limit {was} -> {cur} ({reason})')
            if cur is not None and t - self.t_cmd < 0.5:
                self.pub.publish(self.filtered(self.last_cmd))
        self.pub_obj.publish(String(data=json.dumps(dict(
            stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, speed_limit=cur, reason=reason,
            objects=[{k: (round(v, 2) if isinstance(v, float) else v) for k, v in o.items()} for o in objs]))))
        if self.pub_img.get_subscription_count():
            for o, d in zip(objs, dets):
                x0, y0, x1, y1 = (int(v) for v in d[2:])
                cv2.rectangle(bgr, (x0, y0), (x1, y1), (0, 255, 255), 2)
                cv2.putText(bgr, f"{d[0]} {d[1]:.2f}" + (f" {o['x']:.1f}m" if o['x'] is not None else ''),
                            (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            self.pub_img.publish(Image(header=m.header, height=m.height, width=m.width, encoding='bgr8',
                                       step=m.width * 3, data=bgr.tobytes()))

    def locate(self, det, m):
        """Detection box -> position in base_link from the depth image (x = None when it cannot be measured)."""
        name, score, x0, y0, x1, y1 = det
        o = dict(name=name, score=score, x=None, y_min=None, y_max=None, top=None, width=None, box_frac_h=(y1 - y0) / m.height,
                 centred=abs((x0 + x1) / 2 - m.width / 2) < m.width / 4)
        if self.info is None or self.dinfo is None or self.depth is None:
            return o
        K, D, dm = self.info.k, self.dinfo.k, self.depth
        if dm.encoding != '32FC1':
            return o
        z = np.frombuffer(dm.data, np.float32).reshape(dm.height, dm.step // 4)[:, :dm.width]
        # central part of the box, colour pixel -> ray -> depth pixel (both cameras share one optical frame)
        cx, cy, hw, hh = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 4, (y1 - y0) / 4
        u = [int(np.clip(D[0] * (c - K[2]) / K[0] + D[2], 0, dm.width - 1)) for c in (cx - hw, cx + hw)]
        v = [int(np.clip(D[4] * (c - K[5]) / K[4] + D[5], 0, dm.height - 1)) for c in (cy - hh, cy + hh)]
        patch = z[v[0]:v[1] + 1, u[0]:u[1] + 1]
        patch = patch[np.isfinite(patch) & (patch > 0.15) & (patch < 15.0)]
        if patch.size < 10:
            return o
        d = float(np.percentile(patch, 25))       # the object is in front of its background
        try:
            tf = self.tf_buf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return o
        R, t = quat_matrix(tf.rotation), np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        pts = [R @ np.array([(c - K[2]) / K[0] * d, (cy - K[5]) / K[4] * d, d]) + t for c in (x0, cx, x1)]
        lo, hi = float(min(p[1] for p in pts)), float(max(p[1] for p in pts))
        top_pt = R @ np.array([(cx - K[2]) / K[0] * d, (y0 - K[5]) / K[4] * d, d]) + t
        # height above the ground under the rover: base_link is 0.12 m + lift above it (flat-ground approximation)
        o.update(x=float(pts[1][0]), y_min=lo, y_max=hi, width=hi - lo, top=float(top_pt[2] + 0.12 + self.lift))
        return o


def main():
    rclpy.init()
    node = ObjectSafety()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:                    # let the detector thread finish: exiting under it crashed onnxruntime (signal 11)
        node.stop.set()
        node.new.set()
        if node.thread:
            node.thread.join(timeout=5.0)


if __name__ == '__main__':
    main()
