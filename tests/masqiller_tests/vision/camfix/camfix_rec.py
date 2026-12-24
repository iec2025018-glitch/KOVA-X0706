#!/usr/bin/env python3
"""camfix recorder (inside camfix_harness.sh): drives waypoints with pure pursuit on Gazebo ground truth and saves
colour (jpg) + gray/depth (png, mm) frame pairs at 10 Hz, gyro, ground truth and (optional) live topics to
data/<TAG>_frames + data/<TAG>.jsonl, for offline replay of the terrain classifier and the visual odometry.

Env: TAG, WORLD, WP "x,y;x,y;..." (world frame), SPEED (m/s, default 0.3), LIVE=1 (also log /perception/terrain_ahead,
/perception/terrain_ahead/info, /visual_odom, /visual_odom/info if present), DEADLINE_S (wall s, default 900)
"""
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
TAG, WORLD = os.environ['TAG'], os.environ['WORLD']
DATA = os.path.join(HERE, 'data')
FR = os.path.join(DATA, f'{TAG}_frames')
os.makedirs(FR, exist_ok=True)
T0 = time.time()
DEADLINE = T0 + float(os.environ.get('DEADLINE_S', 900))
OUT = open(os.path.join(DATA, f'{TAG}.jsonl'), 'w')
LOCK = threading.Lock()


def w(rec):
    with LOCK:
        OUT.write(json.dumps(rec) + '\n')


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class GroundTruth:
    def __init__(self, world):
        from gz.msgs.pose_v_pb2 import Pose_V
        from gz.transport import Node as GzNode
        self.last, self.t_log, self.lock = None, -1.0, threading.Lock()
        self.n = GzNode()
        self.n.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.cb)

    def cb(self, m):
        for p in m.pose:
            if p.name == 'masqiller':
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.last = (t, p.position.x, p.position.y, p.position.z, yaw)
                    if t - self.t_log >= 0.02:
                        self.t_log = t
                        w(['gt', round(t, 4), round(p.position.x, 5), round(p.position.y, 5), round(p.position.z, 5),
                           round(q.w, 6), round(q.x, 6), round(q.y, 6), round(q.z, 6)])
                return

    def get(self):
        with self.lock:
            return self.last


class Rec(Node):
    def __init__(s):
        super().__init__('camfix_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.color, s.depth, s.t_frame, s.ci, s.flock = [], [], -1e9, {}, threading.Lock()
        s.nframes = 0
        sub = s.create_subscription
        sub(CameraInfo, '/camera/camera_info', lambda m: s.on_ci('color', m), 2)
        sub(CameraInfo, '/camera/depth/camera_info', lambda m: s.on_ci('depth', m), 2)
        sub(Image, '/camera/image_raw', s.on_color, qos_profile_sensor_data)
        sub(Image, os.environ.get('DEPTH', '/camera/depth/image_raw'), s.on_depth, qos_profile_sensor_data)
        sub(Imu, '/imu/data', lambda m: w(['imu', round(s.st(m), 4), m.angular_velocity.x, m.angular_velocity.y,
                                           m.angular_velocity.z]), qos_profile_sensor_data)
        if os.environ.get('LIVE') == '1':
            from vision_msgs.msg import Classification
            sub(Classification, '/perception/terrain_ahead',
                lambda m: w(['lab', round(s.st(m), 4), [(r.class_id, round(r.score, 3)) for r in m.results]]), 5)
            sub(String, '/perception/terrain_ahead/info', lambda m: w(['labinfo', round(s.now(), 4), m.data]), 5)
            sub(Odometry, '/visual_odom', lambda m: w(['vo', round(s.st(m), 4), m.twist.twist.linear.x,
                                                      m.twist.twist.linear.y, m.twist.twist.angular.z,
                                                      m.twist.covariance[0], m.twist.covariance[7],
                                                      m.twist.covariance[35]]), 10)
            sub(String, '/visual_odom/info', lambda m: w(['voinfo', round(s.now(), 4), m.data]), 10)
        import tf2_ros
        s.buf = tf2_ros.Buffer()
        s.tfl = tf2_ros.TransformListener(s.buf, s)

    @staticmethod
    def st(m):
        return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_ci(s, k, m):
        if k not in s.ci:
            s.ci[k] = dict(k=list(m.k), width=m.width, height=m.height, frame=m.header.frame_id)
            if 'color' in s.ci and 'depth' in s.ci:
                json.dump(s.ci, open(os.path.join(FR, 'camera_info.json'), 'w'))

    def save_tf(s, frame):
        if 'T_bc' in s.ci:
            return
        try:
            tr = s.buf.lookup_transform('base_footprint', frame, rclpy.time.Time()).transform
        except Exception:  # noqa: BLE001
            return
        s.ci['T_bc'] = dict(t=[tr.translation.x, tr.translation.y, tr.translation.z],
                            q=[tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w], frame=frame)
        if 'color' in s.ci and 'depth' in s.ci:
                json.dump(s.ci, open(os.path.join(FR, 'camera_info.json'), 'w'))

    def on_depth(s, m):
        with s.flock:
            s.depth = (s.depth + [m])[-6:]
        s.pair()

    def on_color(s, m):
        s.save_tf(m.header.frame_id)
        with s.flock:
            s.color = (s.color + [m])[-6:]
        s.pair()

    def pair(s):
        st = s.st
        pair = None
        with s.flock:
            for m in s.color:
                t = st(m)
                if t - s.t_frame < 0.095:
                    continue
                best = min(s.depth, key=lambda d: abs(st(d) - t), default=None)
                if best is not None and abs(st(best) - t) <= 0.02:
                    pair = (t, m, best)
                    s.t_frame = t
                    s.color = [c for c in s.color if st(c) > t]
                    break
        if pair is None:
            return
        t, m, d = pair
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        bgr = img[..., ::-1] if m.encoding == 'rgb8' else img
        dd = np.frombuffer(d.data, np.float32).reshape(d.height, d.step // 4)[:, :d.width]
        dm = np.where(np.isfinite(dd), np.clip(dd * 1000, 0, 65535), 0).astype(np.uint16)
        name = f'{t:.4f}'
        cv2.imwrite(os.path.join(FR, f'c_{name}.jpg'), bgr, [cv2.IMWRITE_JPEG_QUALITY, 93])
        cv2.imwrite(os.path.join(FR, f'g_{name}.png'), cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        cv2.imwrite(os.path.join(FR, f'd_{name}.png'), dm)
        s.nframes += 1


def follow(n, gt, path, speed, look=0.45, tol=0.15, timeout=400.0):
    path = np.asarray(path, float)
    seglen = np.r_[0, np.cumsum(np.hypot(*np.diff(path, axis=0).T))]
    i_near, v_cmd, t0 = 0, 0.0, n.now()

    def pub(vx, wz):
        tw = Twist()
        tw.linear.x, tw.angular.z = float(vx), float(wz)
        n.cmd.publish(tw)
    while n.now() - t0 < timeout and time.time() < DEADLINE:
        g = gt.get()
        if g is None:
            time.sleep(0.05)
            continue
        _, x, y, _, yaw = g
        win = path[i_near:i_near + 60]
        i_near += int(np.argmin(np.hypot(win[:, 0] - x, win[:, 1] - y)))
        if i_near >= len(path) - 1 and math.hypot(path[-1, 0] - x, path[-1, 1] - y) < tol:
            break
        j = min(int(np.searchsorted(seglen, seglen[i_near] + look)), len(path) - 1)
        tx, ty = path[j]
        dist_end = seglen[-1] - seglen[i_near]
        a = wrap(math.atan2(ty - y, tx - x) - yaw)
        if abs(a) > math.radians(50):
            v_cmd = 0.0
            pub(0.0, max(-0.6, min(0.6, 1.5 * a)))
        else:
            v_cmd = min(speed * min(1.0, max(0.2, dist_end / 0.6)), v_cmd + 0.5 * 0.05)
            L = max(math.hypot(tx - x, ty - y), 0.2)
            pub(v_cmd * max(0.3, math.cos(a)), 2 * v_cmd * math.sin(a) / L)
        time.sleep(0.05)
    pub(0.0, 0.0)


def densify(pts, step=0.05):
    out = []
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        k = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        out += [(x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k) for i in range(k)]
    return out + [pts[-1]]


def main():
    rclpy.init()
    n = Rec()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    gt = GroundTruth(WORLD)
    while (gt.get() is None or n.nframes < 5) and time.time() < DEADLINE:
        time.sleep(0.5)
    print(f'{time.time() - T0:.0f}s: gt + frames up ({n.nframes})', flush=True)
    t1 = n.now()
    while n.now() - t1 < float(os.environ.get('SETTLE_S', 3.0)) and time.time() < DEADLINE:
        time.sleep(0.1)
    g = gt.get()
    pts = [(g[1], g[2])] + [tuple(map(float, p.split(','))) for p in os.environ['WP'].split(';')]
    w(['drive', 'start', round(n.now(), 4)])
    ts, ws = n.now(), time.time()
    follow(n, gt, densify(pts), float(os.environ.get('SPEED', 0.3)))
    t2 = n.now()
    while n.now() - t2 < 1.5 and time.time() < DEADLINE:
        time.sleep(0.1)
    rtf = (n.now() - ts) / max(time.time() - ws, 1e-3)
    w(['drive', 'end', round(n.now(), 4), round(rtf, 3)])
    OUT.flush()
    print(f'REPORT frames {n.nframes} sim {n.now() - ts:.1f}s rtf {rtf:.3f} end {gt.get()}', flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
