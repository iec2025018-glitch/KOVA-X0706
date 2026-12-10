#!/usr/bin/env python3
"""Sensor timing relay for masqiller (opt-in timing layer; spawn arg timing:=realistic): RPLIDAR A1M8 scan timing and
rotation skew, RealSense D435i latency and timestamp offset. Parameters as teensy_emulator.py (config, profile,
overrides; lidar.* and camera.* of config/masqiller_models/timing_model.yaml). All times are SIM time.

Lidar  (/sim_true/scan -> /scan). gz renders the whole scan at one instant t_ref. The A1M8 turns at 5.5 Hz and
       measures beam i at its own time t_i inside a 182 ms revolution (clockwise: the ROS angle falls with time,
       starting at lidar.start_angle). The real revolution is placed around the snapshot, [t_ref - T/2, t_ref + T/2],
       and every beam is re-measured from the laser pose at t_i (lidar.skew): its ray (origin and direction moved by
       the base motion t_ref -> t_i, lever arm lidar.mount_xy) is looked up in the snapshot (2 fixed-point passes, so
       the parallax of the moved origin is included). Base motion = twist from the ideal /sim_true/joint_states
       (swerve least squares) with the yaw rate of the ideal /sim_true/imu/data gyro.
       Published at t_ref + T/2 + U(lidar.latency), stamped at the scan start (rplidar_ros) / end / middle,
       scan_time = T, time_increment = T / (N - 1) (rplidar_ros convention: positive, although the device turns cw).
Camera (/sim_true/camera/... -> /camera/...): raw (serialized) relay, no deserialisation of the images: each frame is
       published U(camera.latency) after its capture and its header stamp is moved by camera.stamp_offset (patched in
       the CDR bytes). All camera topics with the same capture stamp get the same latency (image + camera_info stay
       paired).
"""
import collections
import heapq
import math
import os
import struct
import sys

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import timing_common as TC  # noqa: E402

NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')
SIGNS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
TWO_PI = 2 * math.pi


def msg_type(topic):
    if topic.endswith('camera_info'):
        return CameraInfo
    if topic.endswith('points'):
        return PointCloud2
    return Image


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


def to_stamp(t):
    return Time(nanoseconds=int(round(t * 1e9))).to_msg()


class TwistHistory:
    """Body twist (vx, vy, wz) of the ideal plant at 100 Hz; integrates relative poses."""

    def __init__(s, hx=0.1403, hy0=0.238, r=0.040):
        s.hx, s.hy0, s.r = hx, hy0, r
        s.h = collections.deque(maxlen=400)        # (t, vx, vy, wz)
        s.gyro = collections.deque(maxlen=800)     # (t, wz)

    def on_js(s, m):
        idx = {n: i for i, n in enumerate(m.name)}
        need = [n + '_wheel_joint' for n in NAMES] + [n + '_steer_joint' for n in NAMES]
        if not all(n in idx for n in need) or len(m.velocity) < len(m.name):
            return
        wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
        wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
        A, b = [], []
        for i, (sx, sy) in enumerate(SIGNS):
            xi, yi = sx * s.hx, sy * (s.hy0 + (wl if sy > 0 else wr))
            th = m.position[idx[NAMES[i] + '_steer_joint']]
            v = m.velocity[idx[NAMES[i] + '_wheel_joint']] * s.r
            A += [[1.0, 0.0, -yi], [0.0, 1.0, xi]]
            b += [v * math.cos(th), v * math.sin(th)]
        sol = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]
        t = stamp_s(m.header.stamp)
        wz = float(sol[2])
        if s.gyro and abs(s.gyro[-1][0] - t) < 0.05:
            wz = s.gyro[-1][1]                        # the gyro is better than the wheels (scrub, slip)
        if s.h and t <= s.h[-1][0]:
            return
        s.h.append((t, float(sol[0]), float(sol[1]), wz))

    def on_imu(s, m):
        s.gyro.append((stamp_s(m.header.stamp), m.angular_velocity.z))

    def covers(s, t):
        return bool(s.h) and s.h[-1][0] >= t

    def rel_pose(s, t_ref, ts):
        """Pose of the base at times ts (array) in the base frame at t_ref -> (x, y, yaw) arrays."""
        h = np.array(s.h)
        if len(h) < 2:
            z = np.zeros_like(ts); return z, z, z
        t, vx, vy, wz = h[:, 0], h[:, 1], h[:, 2], h[:, 3]
        # cumulative pose at the sample times (zero-order hold of each twist over the following interval)
        dt = np.diff(t)
        yaw = np.concatenate([[0.0], np.cumsum(wz[:-1] * dt)])
        ym = yaw[:-1] + 0.5 * wz[:-1] * dt
        x = np.concatenate([[0.0], np.cumsum((np.cos(ym) * vx[:-1] - np.sin(ym) * vy[:-1]) * dt)])
        y = np.concatenate([[0.0], np.cumsum((np.sin(ym) * vx[:-1] + np.cos(ym) * vy[:-1]) * dt)])
        X, Y, W = (np.interp(ts, t, a) for a in (x, y, yaw))
        x0, y0, w0 = (float(np.interp(t_ref, t, a)) for a in (x, y, yaw))
        c, s_ = math.cos(w0), math.sin(w0)
        dx, dy = X - x0, Y - y0
        return c * dx + s_ * dy, -s_ * dx + c * dy, W - w0


def skew_scan(ranges, angle_min, inc, rmin, rmax, t_ref, T, direction, start, pose_fn, mount):
    """Re-measure every beam from the laser pose at its own time. Returns (new ranges, beam times)."""
    r = np.asarray(ranges, dtype=float)
    N = len(r)
    th = angle_min + inc * np.arange(N)
    sgn = -1.0 if direction == 'cw' else 1.0
    frac = np.mod(sgn * (th - start), TWO_PI) / TWO_PI
    t_i = t_ref - T / 2 + frac * T
    bx, by, byaw = pose_fn(t_ref, t_i)                 # base pose at t_i in base frame at t_ref
    mx, my = mount
    # laser origin at t_i, in the laser frame at t_ref (the laser has no rotation relative to the base)
    c, s = np.cos(byaw), np.sin(byaw)
    ox = bx + c * mx - s * my - mx
    oy = by + s * mx + c * my - my
    phi = th + byaw                                    # beam direction in the laser frame at t_ref
    ux, uy = np.cos(phi), np.sin(phi)
    valid0 = np.isfinite(r) & (r >= rmin) & (r <= rmax)

    def lookup(ang):
        k = np.mod(np.rint((ang - angle_min) / inc).astype(int), N)
        return r[k], valid0[k]

    rr, ok = lookup(phi)                               # first guess: snapshot range along the moved direction
    for _ in range(2):
        rr_safe = np.where(ok, rr, 0.0)
        px, py = ox + rr_safe * ux, oy + rr_safe * uy  # where the moved ray would hit at that range
        psi = np.arctan2(py, px)                       # ... seen from the snapshot origin
        R, ok = lookup(psi)
        hx, hy = R * np.cos(psi), R * np.sin(psi)
        rr = np.where(ok, np.hypot(hx - ox, hy - oy), np.inf)
    out = np.where(ok & (rr >= rmin) & (rr <= rmax), rr, np.inf)
    return out, t_i


class TimingRelay(Node):
    def __init__(self):
        super().__init__('timing_relay')
        self.cfg_path = self.declare_parameter('config', '').value
        self.declare_parameter('profile', 'realistic')
        self.declare_parameter('overrides', '')
        self.prefix = self.declare_parameter('true_prefix', '/sim_true').value
        self.reload(self.get_parameter('profile').value, self.get_parameter('overrides').value)
        self.add_on_set_parameters_callback(self.on_params)
        self.q = []                    # heap (release_t, seq, kind, payload)
        self.seq = 0
        self.cam_lat = collections.OrderedDict()
        self.stats = collections.Counter()
        L, C = self.M['lidar'], self.M['camera']
        self.tw = TwistHistory()
        if L.get('enabled', True):
            self.create_subscription(JointState, self.prefix + '/joint_states', self.tw.on_js, 50)
            self.create_subscription(Imu, self.prefix + '/imu/data', self.tw.on_imu, 100)
            self.pub_scan = self.create_publisher(LaserScan, L['topic'], 10)
            self.create_subscription(LaserScan, self.prefix + L['topic'], self.on_scan, 10)
        self.pub_cam = {}
        if C.get('enabled', True):
            for t in C['topics']:
                cls = msg_type(t)
                self.pub_cam[t] = self.create_publisher(cls, t, 10)
                self.create_subscription(cls, self.prefix + t, lambda raw, t=t: self.on_cam(t, raw), 10, raw=True)
        self.pub_diag = self.create_publisher(String, '/timing/relay_stats', 1)
        self.create_timer(0.001, self.tick)
        self.create_timer(2.0, lambda: self.pub_diag.publish(String(data=str(dict(self.stats)))))

    def reload(self, profile, overrides):
        self.M = TC.load_model(self.cfg_path, profile, overrides)
        self.rng = TC.make_rng(self.M.get('seed', 1), 'relay:' + profile + overrides)
        self.passthrough = bool(self.M.get('passthrough'))
        self.get_logger().info(f'timing profile {profile!r} passthrough={self.passthrough} overrides={overrides or "-"}')

    def on_params(self, params):
        prof = self.get_parameter('profile').value; ov = self.get_parameter('overrides').value
        for p in params:
            if p.name == 'profile': prof = p.value
            elif p.name == 'overrides': ov = p.value
        try:
            self.reload(prof, ov)
        except Exception as e:
            return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def push(self, t, kind, payload):
        self.seq += 1
        heapq.heappush(self.q, (t, self.seq, kind, payload))

    # ------------------------------------------------------------------ lidar
    def on_scan(self, m):
        if self.passthrough:
            self.pub_scan.publish(m); return
        L = self.M['lidar']
        if self.rng.random() < float(L.get('drop', 0.0)):
            self.stats['scan_drop'] += 1; return
        t_ref = stamp_s(m.header.stamp); T = float(L['scan_period'])
        rel = t_ref + T / 2 + TC.uniform(self.rng, L['latency'])
        self.push(rel, 'scan', (t_ref, m))

    def emit_scan(self, t_ref, m):
        L = self.M['lidar']; T = float(L['scan_period'])
        out = LaserScan()
        out.header.frame_id = m.header.frame_id
        out.angle_min, out.angle_max, out.angle_increment = m.angle_min, m.angle_max, m.angle_increment
        out.range_min, out.range_max = m.range_min, m.range_max
        N = len(m.ranges)
        if L.get('skew', True) and N > 1 and self.tw.covers(t_ref + T / 2 - 0.011):
            r, _ = skew_scan(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, t_ref, T,
                             L.get('direction', 'cw'), float(L.get('start_angle', math.pi)), self.tw.rel_pose,
                             tuple(L.get('mount_xy', (0.0, 0.0))))
            out.ranges = r.astype(np.float32).tolist()
            self.stats['scan_skewed'] += 1
        else:
            out.ranges = list(m.ranges)
            self.stats['scan_unskewed'] += 1
        out.intensities = list(m.intensities)
        st = {'start': t_ref - T / 2, 'end': t_ref + T / 2}.get(L.get('stamp', 'start'), t_ref)
        out.header.stamp = to_stamp(st)
        out.scan_time = T
        out.time_increment = T / max(N - 1, 1)
        self.pub_scan.publish(out)

    # ------------------------------------------------------------------ camera
    def on_cam(self, topic, raw):
        if self.passthrough:
            self.pub_cam[topic].publish(raw); return
        C = self.M['camera']
        b = bytearray(raw)
        if len(b) < 12 or b[1] != 0x01:                 # not little-endian CDR: pass through
            self.pub_cam[topic].publish(raw); return
        sec, nsec = struct.unpack_from('<iI', b, 4)
        key = sec * 1_000_000_000 + nsec
        if key not in self.cam_lat:
            drop = self.rng.random() < float(C.get('drop', 0.0))
            self.cam_lat[key] = None if drop else TC.uniform(self.rng, C['latency'])
            while len(self.cam_lat) > 64:
                self.cam_lat.popitem(last=False)
        lat = self.cam_lat[key]
        if lat is None:
            self.stats['cam_drop'] += 1; return
        t_cap = key * 1e-9
        ns = int(round((t_cap + float(C.get('stamp_offset', 0.0))) * 1e9))
        struct.pack_into('<iI', b, 4, ns // 1_000_000_000, ns % 1_000_000_000)
        self.push(t_cap + lat, 'cam', (topic, bytes(b)))

    # ------------------------------------------------------------------ release
    def tick(self):
        now = self.now()
        while self.q and self.q[0][0] <= now:
            t, _, kind, p = heapq.heappop(self.q)
            if kind == 'scan':
                self.emit_scan(*p)
            else:
                self.pub_cam[p[0]].publish(p[1])
            self.stats[kind] += 1


def main():
    rclpy.init()
    n = TimingRelay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
