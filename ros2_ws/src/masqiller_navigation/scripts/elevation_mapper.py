#!/usr/bin/env python3
"""Robot-centred rolling elevation map from the front D435i depth image (roadmap B4).

Input
  /camera/depth/image_raw (+ camera_info)   depth image (32FC1 m or 16UC1 mm), frame camera_optical_frame
  /imu/data (attitude_topic)                roll / pitch only (the EKF runs in 2D mode, so TF has no tilt)
  cloud_topics (/lidar/points)              optional PointCloud2 inputs (Unitree L2, lidar:=l2): 360 deg coverage, fused
                                            at <= cloud_rate Hz with sigma cloud_sigma (setup_clouds / on_cloud)
  /odometry/filtered                        body twist, integrated for the base height z along the mapped ground
                                            grade under the robot (>= 25 of 49 gradient cells, no step within
                                            0.3 m), else along the IMU body pitch
  TF odom -> base_footprint (EKF, planar), base_footprint -> camera_optical_frame (static)

Map (frame odom, rows = y, cols = x, square, rolls with the robot)
  height     variance-weighted (1D Kalman) fusion of the highest point per cell and frame; a new reading
             outside the gate (> gate_sigma sigma and > gate_min_m) replaces the cell (moved / newly seen object)
  variance   sigma = depth_sigma0 + depth_k * d^2 (+ attitude error * d), grows with time (process noise)
  slope_deg  from the median central-difference gradient in a slope_window x slope_window window (robust to
             steps: a kerb is a step, not a slope)
  step_m     drop from the cell to the lower of the next 1-2 cells in each of 8 directions, minus the drop the
             median gradient explains (marks only the high side of an edge, one cell wide)
  rough_m    std of the height minus its 5 x 5 box mean (ramps cancel)
  grad_x/y   median gradient (dz/dx, dz/dy) for direction-dependent (uphill) costs

Output
  /elevation_map/cells   sensor_msgs/PointCloud2, one point per known cell: x y z(height) variance slope_deg
                         step_m rough_m grad_x grad_y (frame odom); consumed by masqiller_terrain_layer
  /elevation_map/height  nav_msgs/OccupancyGrid, height for RViz (0..100 = height_vis_min..max)
  /elevation_map/stats   std_msgs/String (JSON): timing, cells, base z, input_age_s (per input, s of sim time)
Freshness contract (25 Dec, change_reasons/23): /elevation_map/cells (and /height) carry header.stamp = the DATA time
  of the map (map_data_stamp(): the newest sensor input received, but never more than fuse_gap_s past the newest input
  actually fused, and never past the attitude IMU + imu_gap_s when use_attitude), NOT now(). The map is re-published
  on the timer as before, so a frozen camera / lidar / IMU shows as a map whose stamp stops advancing: consumers judge
  age = now - header.stamp (reconfig_policy map_stale_s). Inputs that never arrived or went silent are logged
  (throttled warning, input_warn_s).
  /elevation_map/input_status  std_msgs/String (JSON, 1 Hz, mapfix 25 Dec, change_reasons/36): input_status_msg():
                         {t, warn_s, primary (the depth topic), primary_silent, silent: [{name, age_s (null = never)}],
                         input_age_s}; reconfig_policy caps the speed (blind_cam_speed) while the primary is silent.
  /elevation_map/vegetation  std_msgs/String (JSON, veg_enabled): vegetation layer state, learned rolling resistance,
                         last proprioceptive event (setup_vegetation / vegetation_layer.py)
Vegetation (veg_enabled, default on): z / slope / step / rough / grad are computed on the SUPPORT surface (the ground
under porous vegetation such as tall grass; impenetrable surfaces, e.g. a rock hidden in grass, are kept), and the
cells cloud gets 4 more fields: top_z veg_h veg (0 none, 1 vegetation, 2 confirmed by the wheels, 3 impassable for
this motor) crr. Off: output identical to the max-height map.
"""
import json
import math
import os
import sys
import time
import warnings

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
from std_msgs.msg import String
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import vegetation_layer as VL  # noqa: E402

FIELDS = ('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y')


def map_data_stamp(newest_in, newest_fused, fuse_gap_s, imu_t=None, imu_gap_s=0.5):
    """Data time of the map (s, sensor clock) or None. newest_in: newest depth / cloud header stamp received (the
    sensor is alive; throttled frames count); newest_fused: newest input actually fused (TF ok). The stamp never runs
    ahead of the fused data by more than fuse_gap_s (a frozen TF / failing fusion ages the map), and with an attitude
    IMU (imu_t not None) never more than imu_gap_s past the last IMU message (a frozen IMU ages the map too)."""
    if newest_in is None or newest_fused is None:
        return None
    t = min(newest_in, newest_fused + fuse_gap_s)
    if imu_t is not None:
        t = min(t, imu_t + imu_gap_s)
    return t


def silent_inputs(now, last_seen, t_start, warn_s):
    """Inputs (name -> last header stamp or None) silent for more than warn_s: [(name, age_s or None = never)].
    An input that never arrived is reported only once warn_s has passed since t_start (start-up grace)."""
    out = []
    for name, t in sorted(last_seen.items()):
        if t is None:
            if now - t_start > warn_s:
                out.append((name, None))
        elif now - t > warn_s:
            out.append((name, round(now - t, 2)))
    return out


def input_status_msg(now, silent, primary, warn_s, ages=None):
    """/elevation_map/input_status payload (mapfix, change_reasons/36) from silent_inputs() output: which inputs are
    silent (age_s None = never arrived), and whether the primary depth camera is one of them."""
    sl = [dict(name=n, age_s=a) for n, a in silent]
    return dict(t=round(now, 2), warn_s=warn_s, primary=primary, primary_silent=any(e['name'] == primary for e in sl),
                silent=sl, input_age_s=ages or {})


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def windows(a, k, fill=np.nan):
    """k x k sliding windows of a 2D array (same shape output, NaN padded): shape (H, W, k*k)."""
    p = k // 2
    ap = np.pad(a, p, mode='constant', constant_values=fill)
    w = np.lib.stride_tricks.sliding_window_view(ap, (k, k))
    return w.reshape(a.shape[0], a.shape[1], k * k)


def shift(a, dx, dy):
    """b[iy, ix] = a[iy + dy, ix + dx] (NaN outside)."""
    b = np.full_like(a, np.nan)
    H, W = a.shape
    ys, yd = (slice(dy, H), slice(0, H - dy)) if dy >= 0 else (slice(0, H + dy), slice(-dy, H))
    xs, xd = (slice(dx, W), slice(0, W - dx)) if dx >= 0 else (slice(0, W + dx), slice(-dx, W))
    b[yd, xd] = a[ys, xs]
    return b


def win_nanmedian(w):
    """median over the last axis ignoring NaN (sort-based, ~7x faster than np.nanmedian)."""
    s = np.sort(w, axis=2)
    c = np.isfinite(w).sum(2)
    lo = np.maximum((c - 1) // 2, 0)[..., None]
    hi = np.maximum(c // 2, 0)[..., None]
    m = 0.5 * (np.take_along_axis(s, lo, 2)[..., 0] + np.take_along_axis(s, hi, 2)[..., 0])
    m[c == 0] = np.nan
    return m


def box_nanmean(a, k):
    """NaN-aware k x k box mean via integral images."""
    p = k // 2
    v = np.isfinite(a)
    s = np.pad(np.where(v, a, 0.0), p)
    c = np.pad(v.astype(np.float64), p)
    S = np.pad(s.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    C = np.pad(c.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    H, W = a.shape
    ss = S[k:k + H, k:k + W] - S[:H, k:k + W] - S[k:k + H, :W] + S[:H, :W]
    cc = C[k:k + H, k:k + W] - C[:H, k:k + W] - C[k:k + H, :W] + C[:H, :W]
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(cc > 0, ss / np.maximum(cc, 1), np.nan), cc


class ElevationMapper(Node):
    def __init__(self):
        super().__init__('elevation_mapper')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.map_frame = P('map_frame', 'odom')
        self.base_frame = P('base_frame', 'base_footprint')
        self.size = P('size_m', 8.0)
        self.res = P('resolution', 0.05)
        self.recenter = P('recenter_distance', 0.5)
        self.max_rate = P('max_update_rate', 6.0)        # depth frames fused per second (max)
        self.pub_rate = P('publish_rate', 4.0)
        self.stride = P('pixel_stride', 4)
        self.min_range = P('min_range', 0.25)
        self.max_range = P('max_range', 4.0)
        self.sigma0 = P('depth_sigma0', 0.003)
        self.depth_k = P('depth_k', 0.004)               # D435-like: sigma ~ k d^2 (1.6 cm at 2 m)
        self.att_sigma = math.radians(P('attitude_sigma_deg', 0.15))
        self.q_time = P('process_noise', 2.0e-6)          # variance growth, m^2/s
        self.gate_sigma = P('gate_sigma', 3.0)
        self.gate_min = P('gate_min_m', 0.03)
        self.min_z = P('min_height_rel', -1.0)            # points outside this band (rel. to base) are dropped
        self.max_z = P('max_height_rel', 0.6)
        self.self_box = P('self_filter_box', [-0.30, 0.30, -0.50, 0.50])   # base frame x0 x1 y0 y1
        self.slope_win = P('slope_window', 7)
        self.rough_win = P('rough_window', 5)
        # opt-in (31 Dec, change_reasons/61): median filter of the height grid (odd window, cells) before the layers
        # AND in the published z; removes noise-made obstacles with sensor noise on. 0 = off (unchanged behaviour)
        self.height_median = int(P('height_median', 0))
        self.use_att = P('use_attitude', True)
        self.integrate_z = P('integrate_z', True)
        # base z from the mapped grade only with enough support and no step within the radius (else IMU pitch)
        self.zgrad_min_support = P('zgrad_min_support', 25)
        self.zgrad_max_step = P('zgrad_max_step', 0.02)
        self.zgrad_step_radius = P('zgrad_step_radius', 0.30)
        self.vis_min, self.vis_max = P('height_vis_min', -0.3), P('height_vis_max', 0.5)
        depth_topic = P('depth_topic', '/camera/depth/image_raw')
        info_topic = P('info_topic', '/camera/depth/camera_info')
        att_topic = P('attitude_topic', '/imu/data')
        odom_topic = P('odom_topic', '/odometry/filtered')
        # freshness (25 Dec, change_reasons/23): see the module doc and map_data_stamp()
        self.fuse_gap_s = P('fuse_gap_s', 0.5)
        self.imu_gap_s = P('imu_gap_s', 0.5)
        self.input_warn_s = P('input_warn_s', 2.0)
        self.depth_topic = depth_topic
        self.in_seen = {depth_topic: None}   # header stamp (s) of the newest message per input; None = never
        self.t_fused = None                  # header stamp (s) of the newest input actually fused
        self.t_imu = None
        self.t_start = None

        self.N = int(round(self.size / self.res))
        self.h = np.full((self.N, self.N), np.nan)
        self.v = np.full((self.N, self.N), np.nan)
        self.ox = self.oy = None             # map lower-left corner (odom)
        self.rays = None
        self.rp = (0.0, 0.0)
        self.z = 0.0
        self.last_odom_t = None
        self.last_fuse = 0.0
        self.last_t = None
        self.T_bc = None
        self.grad = None                     # (grad_x, grad_y, ox, oy) of the last layer computation
        self.stats = dict(frames=0, fuse_ms=0.0, layers_ms=0.0, points=0, tf_fail=0)
        self.tfb = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Imu, att_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.pub_cells = self.create_publisher(PointCloud2, '/elevation_map/cells', 2)
        self.pub_grid = self.create_publisher(OccupancyGrid, '/elevation_map/height', 2)
        self.pub_stats = self.create_publisher(String, '/elevation_map/stats', 2)
        self.pub_inputs = self.create_publisher(String, '/elevation_map/input_status', 2)
        self.create_timer(1.0 / self.pub_rate, self.publish)
        self.create_timer(1.0, self.check_inputs)
        self.setup_clouds()                  # extra 3D inputs (lidar), see setup_clouds
        self.setup_vegetation()              # vegetation-aware support surface, see setup_vegetation
        self.get_logger().info(f'elevation map {self.N}x{self.N} @ {self.res} m in {self.map_frame}, depth {depth_topic}')

    # ------------------------------------------------------------------ freshness (25 Dec, change_reasons/23)
    def mark_seen(self, name, t):
        old = self.in_seen.get(name)
        self.in_seen[name] = t if old is None or t > old or t < old - 1.0 else old   # (clock jump back: take it)

    def mark_fused(self, t):
        self.t_fused = t if self.t_fused is None or t > self.t_fused or t < self.t_fused - 1.0 else self.t_fused

    def data_time(self):
        seen = [t for t in self.in_seen.values() if t is not None]
        return map_data_stamp(max(seen) if seen else None, self.t_fused, self.fuse_gap_s,
                              self.t_imu if self.use_att else None, self.imu_gap_s)

    def check_inputs(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return                           # sim clock not running yet
        if self.t_start is None:
            self.t_start = now
            return
        self.stats['input_age_s'] = {k: (None if t is None else round(now - t, 2)) for k, t in self.in_seen.items()}
        if self.use_att:
            self.stats['input_age_s']['imu'] = None if self.t_imu is None else round(now - self.t_imu, 2)
        td = self.data_time()
        self.stats['map_age_s'] = None if td is None else round(now - td, 2)
        silent = silent_inputs(now, self.in_seen, self.t_start, self.input_warn_s)
        try:   # mapfix (change_reasons/36): the speed logic gets the silent-input list, not only the log
            self.pub_inputs.publish(String(data=json.dumps(input_status_msg(
                now, silent, self.depth_topic, self.input_warn_s, self.stats.get('input_age_s')))))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'input_status not published ({e})', throttle_duration_sec=30.0)
        for name, age in silent:
            if age is None:
                self.get_logger().warning(f'input {name}: no message since start ({now - self.t_start:.0f} s); '
                                          f'{"depth camera missing? the map comes from the other inputs only" if name == self.depth_topic else "sensor missing?"}',
                                          throttle_duration_sec=10.0)
            else:
                self.get_logger().warning(f'input {name}: silent for {age:.1f} s (frozen or dropped sensor); '
                                          f'map data age {self.stats["map_age_s"]} s', throttle_duration_sec=5.0)

    # ------------------------------------------------------------------ inputs
    def on_info(self, m):
        if self.rays is not None and self.rays[0] == (m.width, m.height):
            return
        fx, fy, cx, cy = m.k[0], m.k[4], m.k[2], m.k[5]
        u = np.arange(self.stride // 2, m.width, self.stride)
        v = np.arange(self.stride // 2, m.height, self.stride)
        uu, vv = np.meshgrid(u, v)
        r = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, dtype=float)], -1).reshape(-1, 3)
        self.rays = ((m.width, m.height), u, v, r)
        self.depth_K = [float(q) for q in m.k]            # vegetation layer's range-texture cue
        self.get_logger().info(f'depth intrinsics {m.width}x{m.height} fx {fx:.1f}: {len(r)} rays per frame')

    def on_imu(self, m):
        q = m.orientation
        if q.x == 0 and q.y == 0 and q.z == 0 and q.w == 0:
            return
        self.t_imu = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        self.rp = (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                   math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

    def on_odom(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        if self.last_odom_t is not None and self.integrate_z:
            dt = min(max(t - self.last_odom_t, 0.0), 0.2)
            vx, vy = m.twist.twist.linear.x, m.twist.twist.linear.y
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            g = self.ground_gradient(m.pose.pose.position.x, m.pose.pose.position.y)
            if g is not None:
                # climb rate from the mapped ground grade under the robot (independent of any z offset; the body
                # pitch also contains the suspension tilt: 12.3 deg body vs 10 deg board -> +22 % z drift)
                c, s_ = math.cos(yaw), math.sin(yaw)
                self.z += (g[0] * (c * vx - s_ * vy) + g[1] * (s_ * vx + c * vy)) * dt
                self.stats['z_source'] = 'map'
            else:
                r, p = self.rp
                self.z += (-math.sin(p) * vx + math.cos(p) * math.sin(r) * vy) * dt
                self.stats['z_source'] = 'imu'
        self.last_odom_t = t

    def ground_gradient(self, x, y):
        """median map gradient (dz/dx, dz/dy) at (x, y) from the last layer computation, or None."""
        if self.grad is None:
            return None
        gx, gy, sup, step, ox, oy = self.grad
        ix, iy = int((x - ox) / self.res), int((y - oy) / self.res)
        k = int(round(self.zgrad_step_radius / self.res))
        if not (k <= ix < gx.shape[1] - k and k <= iy < gx.shape[0] - k):
            return None
        a, b = gx[iy, ix], gy[iy, ix]
        if not (np.isfinite(a) and np.isfinite(b)) or sup[iy, ix] < self.zgrad_min_support:
            return None                      # unknown / sparse ground under the robot: IMU fallback
        st = step[iy - k:iy + k + 1, ix - k:ix + k + 1]
        if np.nanmax(np.nan_to_num(st, nan=0.0)) >= self.zgrad_max_step:
            return None                      # a step near the wheels: the median grade misses it, IMU fallback
        return float(a), float(b)

    # ------------------------------------------------------------------ fusion
    def roll_to(self, x, y):
        half = self.size / 2
        if self.ox is None:
            self.ox, self.oy = round((x - half) / self.res) * self.res, round((y - half) / self.res) * self.res
            return
        dx, dy = x - (self.ox + half), y - (self.oy + half)
        if math.hypot(dx, dy) < self.recenter:
            return
        sx, sy = int(round(dx / self.res)), int(round(dy / self.res))
        for a in (self.h, self.v):
            a[:] = np.roll(a, (-sy, -sx), axis=(0, 1))
            if sy > 0:
                a[-sy:, :] = np.nan
            elif sy < 0:
                a[:-sy, :] = np.nan
            if sx > 0:
                a[:, -sx:] = np.nan
            elif sx < 0:
                a[:, :-sx] = np.nan
        self.ox += sx * self.res
        self.oy += sy * self.res

    def on_depth(self, m):
        # throttle on the image stamp (sim time in simulation): the map must not depend on the real-time factor
        now = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        self.mark_seen(self.depth_topic, now)
        if now < self.last_fuse - 1.0:
            self.last_fuse = -1e9                 # clock jumped back (sim reset)
        if self.rays is None or now - self.last_fuse < 1.0 / self.max_rate - 1e-3:
            return
        self.last_fuse = now
        t0 = time.perf_counter()
        (W, H), us, vs, rays = self.rays
        if (m.width, m.height) != (W, H):
            return
        if m.encoding == '32FC1':
            img = np.frombuffer(m.data, dtype=np.float32).reshape(H, m.step // 4)[:, :W]
            d = img[np.ix_(vs, us)].reshape(-1).astype(np.float64)
        elif m.encoding in ('16UC1', 'mono16'):
            img = np.frombuffer(m.data, dtype=np.uint16).reshape(H, m.step // 2)[:, :W]
            d = img[np.ix_(vs, us)].reshape(-1).astype(np.float64) * 1e-3
        else:
            self.get_logger().warning(f'unsupported depth encoding {m.encoding}', throttle_duration_sec=10.0)
            return
        ok = np.isfinite(d) & (d > self.min_range) & (d < self.max_range)
        if not ok.any():
            return
        d = d[ok]
        pc = rays[ok] * d[:, None]           # optical frame
        stamp = Time.from_msg(m.header.stamp)
        try:
            if self.T_bc is None:
                tr = self.tfb.lookup_transform(self.base_frame, m.header.frame_id, Time()).transform
                self.T_bc = (quat_to_R(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w),
                             np.array([tr.translation.x, tr.translation.y, tr.translation.z]))
            try:
                tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, stamp,
                                               timeout=Duration(seconds=0.05)).transform
            except tf2_ros.ExtrapolationException:
                tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except Exception as e:  # noqa: BLE001
            self.stats['tf_fail'] += 1
            self.get_logger().warning(f'tf: {e}', throttle_duration_sec=5.0)
            return
        Rbc, tbc = self.T_bc
        tbc = self.lift_offset(tbc)          # the body is raised by the lifts (not in TF)
        pb = pc @ Rbc.T + tbc                # base frame (body)
        x0, x1, y0, y1 = self.self_box
        keep = ~((pb[:, 0] > x0) & (pb[:, 0] < x1) & (pb[:, 1] > y0) & (pb[:, 1] < y1))
        q = tb.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r, p = self.rp if self.use_att else (0.0, 0.0)
        Rw = rpy_to_R(r, p, yaw)
        tw = np.array([tb.translation.x, tb.translation.y, self.z + tb.translation.z])
        pw = pb[keep] @ Rw.T + tw
        d = d[keep]
        zrel = pw[:, 2] - tw[2]
        band = (zrel > self.min_z) & (zrel < self.max_z)
        pw, d = pw[band], d[band]
        self.roll_to(tw[0], tw[1])
        ix = np.floor((pw[:, 0] - self.ox) / self.res).astype(np.int64)
        iy = np.floor((pw[:, 1] - self.oy) / self.res).astype(np.int64)
        inb = (ix >= 0) & (ix < self.N) & (iy >= 0) & (iy < self.N)
        ix, iy, z, d = ix[inb], iy[inb], pw[inb, 2], d[inb]
        var = (self.sigma0 + self.depth_k * d * d) ** 2 + (self.att_sigma * d) ** 2
        flat = iy * self.N + ix
        zmax = np.full(self.N * self.N, -np.inf)
        np.maximum.at(zmax, flat, z)
        vmin = np.full(self.N * self.N, np.inf)
        np.minimum.at(vmin, flat, var)
        cells = np.nonzero(np.isfinite(zmax))[0]
        zm, vm = zmax[cells], vmin[cells]
        # time-based process noise on the whole map
        tnow = stamp.nanoseconds * 1e-9
        if self.last_t is not None:
            self.v += self.q_time * max(0.0, tnow - self.last_t)
        self.last_t = tnow
        hf, vf = self.h.reshape(-1), self.v.reshape(-1)
        h0, v0 = hf[cells], vf[cells]
        new = ~np.isfinite(h0)
        gate = np.maximum(self.gate_sigma * np.sqrt(np.where(new, 0, v0) + vm), self.gate_min)
        reset = new | (np.abs(zm - h0) > gate)
        kal = ~reset
        hn = np.where(reset, zm, (vm * h0 + v0 * zm) / (v0 + vm))
        vn = np.where(reset, vm, v0 * vm / (v0 + vm))
        hf[cells], vf[cells] = hn, vn
        self.stats['frames'] += 1
        self.mark_fused(stamp.nanoseconds * 1e-9)
        self.stats['points'] = int(len(z))
        self.stats['cells_updated'] = int(len(cells))
        self.stats['cells_reset'] = int(reset.sum() - new.sum())
        self.stats['cells_kalman'] = int(kal.sum())
        self.stats['fuse_ms'] = round((time.perf_counter() - t0) * 1e3, 1)
        self.veg_observe(Rw @ tbc + tw, pw[inb], d, var, self.sigma0 + self.depth_k * d * d, tnow,
                         cam=(m.header, Rw, tw, Rbc, tbc, img))

    # ------------------------------------------------------------------ extra 3D inputs (360 deg coverage)
    # Separate from on_depth on purpose (merge-friendly): every PointCloud2 in cloud_topics (default the Unitree L2
    # /lidar/points, which only exists with lidar:=l2 / sensor_mount:=v1) is throttled, cropped to the map, self- and
    # band-filtered in numpy and fused into the same height / variance grid with the same Kalman / gate rule.
    def setup_clouds(self):
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        topics = [t for t in P('cloud_topics', ['/lidar/points']) if t]
        self.cloud_rate = P('cloud_rate', 5.0)               # clouds fused per second per topic (max)
        self.cloud_stride = max(1, int(P('cloud_stride', 1)))
        self.cloud_min_range = P('cloud_min_range', 0.30)    # m from the sensor (own body hits, ring noise)
        self.cloud_max_range = P('cloud_max_range', 0.0)     # m; <= 0: the map half diagonal
        self.cloud_sigma = P('cloud_sigma', 0.02)            # m range sigma (Unitree L2: +-2 cm)
        # vertical scan-to-map alignment (Y2b v2, 25 Dec): the base z (integrate_z / IMU fallback, lift moves) drifts a few
        # cm between frames; the camera refreshes the map ahead, but the 360 deg L2 also writes the map behind / beside
        # from older z, so cells fused at different times disagree -> false steps / rough / side slope (rear map on open
        # ground: 18.5 % lethal cells vs 6.7 % ahead). Each cloud is shifted in z by the median offset between its locally
        # flat cells and the map (median over >= cloud_zalign_min cells, |offset| < cloud_zalign_gate), else unchanged.
        self.cloud_zalign = P('cloud_zalign', True)
        self.cloud_zalign_flat = P('cloud_zalign_flat', 0.02)  # m z spread of a cell's points in this frame: 'flat'
        self.cloud_zalign_gate = P('cloud_zalign_gate', 0.15)  # m offsets beyond this are other surfaces (not used)
        self.cloud_zalign_min = int(P('cloud_zalign_min', 30))
        # anchor (phantom terrain 25 Dec, R7 / L1 / L2 lap-2 start): the clouds were aligned to a map the L2 itself had
        # written, so its level walked away from the base z (cloud_dz -0.085 .. -0.12 for the whole reverse leg) while
        # the camera (never aligned) kept writing at the base z: a 0.115 m step where camera cells meet L2 cells ->
        # step_up 0.12 / rough / a 'gap' at the edge / obstacle -> lift 80 mm, path_blocked at x 0.2 (R7). An offset
        # beyond cloud_zalign_max is the map being wrong, not frame drift: the cloud is fused unshifted (the Kalman
        # gate then resets the walked cells to the base-z level).
        self.cloud_zalign_max = P('cloud_zalign_max', 0.04)
        # ... and the offset is a base-z error, not an L2 error (R7 tap 25 Dec: the raw L2 ground matched the base z to 2 mm;
        # R8: the base z walked -0.08 .. -0.50 over a lap (IMU fallback / map-grade integration) and the L2 offset sat at
        # the +-0.04 cap, i.e. the camera (follows the base z, never aligned) and the L2 (follows the map) wrote up to the
        # 4 cm step_climb_max apart -> step_up / step_too_high at the lap-2 start). cloud_zalign_base_gain of each
        # accepted offset is added to the base z, so the camera frames that follow land on the map level too.
        self.cloud_zalign_base_gain = P('cloud_zalign_base_gain', 1.0)
        # ... through a deadband: only the part of |dz| beyond cloud_zalign_base_db moves the base z. A pure integrator
        # of every offset also integrates the L2-vs-map bias in grass (~1 mm a cloud on the Y2b v7z reverse leg: the base z
        # walked -0.07 m in 40 s, camera cells then landed 4-7 cm below the L2 / older cells); a real base-z drift (R8: tens
        # of cm) still gets corrected to within the deadband.
        self.cloud_zalign_base_db = P('cloud_zalign_base_db', 0.01)
        self.cloud_T = {}                                     # frame_id -> (R, t) sensor -> base (static)
        self.cloud_last = {}
        self.stats['clouds'] = {}
        # self-filter for the clouds (24 Dec, inverted L2): the robot's own body / wheels / arms, a footprint box that
        # follows the measured width (width joints from /joint_states; until they arrive: the widest setting). It is a
        # 2D box in base_footprint over all heights, so it holds at every lift (the lift only moves the body in z).
        self.cs_dynamic = P('cloud_self_dynamic', True)       # False: the static self_filter_box (as on_depth)
        self.cs_x = P('cloud_self_x', [-0.29, 0.29])          # m, rear / front body extent incl. ToFs, camera, bumpers
        self.cs_hw = P('cloud_self_half_width', 0.37)         # m at width offset 0 (rig: robot hits to 0.364 m)
        self.cs_hw_min = P('cloud_self_half_width_min', 0.30)  # m: the fixed chassis (rig: 0.294 m at width -0.12)
        self.cs_margin = P('cloud_self_margin', 0.03)
        self.cs_joints = P('cloud_self_width_joints', ['width_left_joint', 'width_right_joint'])
        self.cs_wmax = P('cloud_self_width_max', 0.108)       # m, used until the joints are known
        self.cs_w = None
        # lift compensation (rocks 25 Dec): the camera and the L2 sit on the body, which the four lead-screw lifts raise
        # up to 80 mm, but base_footprint -> base_link is a fixed 0.12 m in TF. Raised 45-50 mm, every fresh frame put
        # the ground 45-50 mm too low, while the cells in the self-filter zone under / next to the body kept their
        # pre-lift height: the 90 mm rock under the rear edge then stood 0.125 m above the fresh ground -> path_blocked
        # for good (e1_soak x 8.22, R4 x 9.16, reverse over the rocks). The mean lift joint position is added to the
        # sensor height (body roll / pitch from unequal lifts is in the IMU attitude already).
        self.lift_comp = P('lift_compensation', True)
        self.lift_joints = P('lift_joints', ['front_left_lift_joint', 'front_right_lift_joint',
                                             'rear_left_lift_joint', 'rear_right_lift_joint'])
        self.lift_m = 0.0
        if self.cs_dynamic or self.lift_comp:
            from sensor_msgs.msg import JointState
            self.create_subscription(JointState, '/joint_states', self.on_cloud_js, 10)
        for t in topics:
            self.in_seen.setdefault(t, None)   # freshness: an input that never arrives is reported
            self.create_subscription(PointCloud2, t, lambda m, t=t: self.on_cloud(t, m), qos_profile_sensor_data)
        if topics:
            self.get_logger().info(f'extra clouds fused at <= {self.cloud_rate} Hz: {topics}')

    def on_cloud_js(self, m):
        try:
            self.cs_w = tuple(m.position[m.name.index(j)] for j in self.cs_joints)
        except (ValueError, IndexError):
            pass
        if self.lift_comp:
            ls = [m.position[m.name.index(j)] for j in self.lift_joints if j in m.name]
            if ls and len(ls) == len(self.lift_joints):
                self.lift_m = float(sum(ls) / len(ls))
                self.stats['lift_m'] = round(self.lift_m, 4)

    def lift_offset(self, t):
        """sensor -> base translation t with the body lift added (lift_compensation)."""
        return t + np.array([0.0, 0.0, self.lift_m]) if self.lift_comp else t

    def cloud_self_keep(self, pb):
        """mask of the base-frame cloud points that are NOT the robot itself (width-aware footprint box)."""
        if not self.cs_dynamic:
            x0, x1, y0, y1 = self.self_box
        else:
            wl, wr = self.cs_w if self.cs_w is not None else (self.cs_wmax, self.cs_wmax)
            mg = self.cs_margin
            x0, x1 = self.cs_x[0] - mg, self.cs_x[1] + mg
            y0, y1 = -(max(self.cs_hw + wr, self.cs_hw_min) + mg), max(self.cs_hw + wl, self.cs_hw_min) + mg
        return ~((pb[:, 0] > x0) & (pb[:, 0] < x1) & (pb[:, 1] > y0) & (pb[:, 1] < y1))

    @staticmethod
    def cloud_xyz(m):
        """PointCloud2 -> (N, 3) float64 of the finite x y z (any point_step / field order, FLOAT32 fields)."""
        off = {f.name: f.offset for f in m.fields if f.datatype == PointField.FLOAT32}
        n = m.width * m.height
        if n == 0 or not all(k in off for k in 'xyz') or m.is_bigendian:
            return None
        dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                       'offsets': [off['x'], off['y'], off['z']], 'itemsize': m.point_step})
        if m.row_step == m.width * m.point_step:
            a = np.frombuffer(m.data, dtype=dt, count=n)
        else:   # padded rows
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.row_step)[:, :m.width * m.point_step]
            a = np.ascontiguousarray(raw).view(dt).reshape(-1)
        p = np.stack([a['x'], a['y'], a['z']], -1).astype(np.float64)
        return p[np.isfinite(p).all(1)]

    def on_cloud(self, topic, m):
        # throttle on the cloud stamp (sim time in simulation), as on_depth: at RTF < 1 a wall-clock throttle fused
        # every frame of a 10 Hz lidar, so the map (and the cost) depended on the real-time factor
        now = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        self.mark_seen(topic, now)
        if now < self.cloud_last.get(topic, -1e9) - 1.0:
            self.cloud_last[topic] = -1e9          # clock jumped back (sim reset)
        if now - self.cloud_last.get(topic, -1e9) < 1.0 / self.cloud_rate - 1e-3:
            return
        self.cloud_last[topic] = now
        t0 = time.perf_counter()
        ps = self.cloud_xyz(m)
        if ps is None or not len(ps):
            return
        if self.cloud_stride > 1:
            ps = ps[::self.cloud_stride]
        rng = np.sqrt((ps * ps).sum(1))
        rmax = self.cloud_max_range if self.cloud_max_range > 0 else self.size / math.sqrt(2)
        ok = (rng > self.cloud_min_range) & (rng < rmax)
        ps, rng = ps[ok], rng[ok]
        stamp = Time.from_msg(m.header.stamp)
        try:
            if m.header.frame_id not in self.cloud_T:
                tr = self.tfb.lookup_transform(self.base_frame, m.header.frame_id, Time()).transform
                self.cloud_T[m.header.frame_id] = (
                    quat_to_R(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w),
                    np.array([tr.translation.x, tr.translation.y, tr.translation.z]))
            try:
                tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, stamp,
                                               timeout=Duration(seconds=0.05)).transform
            except tf2_ros.ExtrapolationException:
                tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except Exception as e:  # noqa: BLE001
            self.stats['tf_fail'] += 1
            self.get_logger().warning(f'tf ({topic}): {e}', throttle_duration_sec=5.0)
            return
        Rs, ts = self.cloud_T[m.header.frame_id]
        ts = self.lift_offset(ts)            # the body is raised by the lifts (not in TF)
        pb = ps @ Rs.T + ts                  # base frame (body)
        keep = self.cloud_self_keep(pb)
        self.stats['cloud_self_removed'] = int((~keep).sum())
        q = tb.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r, p = self.rp if self.use_att else (0.0, 0.0)
        tw = np.array([tb.translation.x, tb.translation.y, self.z + tb.translation.z])
        pw = pb[keep] @ rpy_to_R(r, p, yaw).T + tw
        d = rng[keep]
        zrel = pw[:, 2] - tw[2]
        band = (zrel > self.min_z) & (zrel < self.max_z)
        pw, d = pw[band], d[band]
        var = self.cloud_sigma ** 2 + (self.att_sigma * d) ** 2
        self.roll_to(tw[0], tw[1])
        rcol = self.veg_rear_colour(stamp, pw, rpy_to_R(r, p, yaw), tw) if self.veg is not None and self.veg_clouds else None
        if self.cloud_zalign and len(pw):
            self.apply_zalign(pw)
        n_cells = self.fuse_world(pw, var, stamp.nanoseconds * 1e-9)
        self.mark_fused(stamp.nanoseconds * 1e-9)
        if self.veg is not None and self.veg_clouds:
            self.veg_observe(rpy_to_R(r, p, yaw) @ ts + tw, pw, d, var, np.full(len(d), self.cloud_sigma),
                             stamp.nanoseconds * 1e-9, cloud=True, col=rcol, rear=rcol is not None)
        self.stats['clouds'][topic] = dict(n=self.stats['clouds'].get(topic, {}).get('n', 0) + 1, points=int(len(pw)),
                                           cells=n_cells, ms=round((time.perf_counter() - t0) * 1e3, 2))

    def apply_zalign(self, pw):
        """z-align an odom-frame cloud (in place) to the map and move the base z by the same offset (gain): -> dz."""
        dz = self.zalign(pw)
        self.stats['cloud_dz'] = None if dz is None else round(dz, 4)
        if dz is not None:
            pw[:, 2] += dz
            db = getattr(self, 'cloud_zalign_base_db', 0.0)
            self.z += getattr(self, 'cloud_zalign_base_gain', 0.0) * math.copysign(max(abs(dz) - db, 0.0), dz)
        return dz

    def zalign(self, pw):
        """median z offset map - frame over the frame's locally flat cells that the map knows, or None."""
        ix = np.floor((pw[:, 0] - self.ox) / self.res).astype(np.int64)
        iy = np.floor((pw[:, 1] - self.oy) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.N) & (iy >= 0) & (iy < self.N)
        if ok.sum() < self.cloud_zalign_min:
            return None
        f, z = iy[ok] * self.N + ix[ok], pw[ok, 2]
        o = np.lexsort((z, f))
        fs, zs = f[o], z[o]
        start = np.r_[True, fs[1:] != fs[:-1]]
        idx = np.nonzero(start)[0]
        cnt = np.diff(np.r_[idx, len(fs)])
        zmin = zs[idx]
        zmax = zs[np.r_[idx[1:], len(fs)] - 1]
        cell = fs[idx]
        h = self.h.reshape(-1)[cell]
        m = (cnt >= 2) & (zmax - zmin < self.cloud_zalign_flat) & np.isfinite(h)
        d = h[m] - zmax[m]
        d = d[np.abs(d) < self.cloud_zalign_gate]
        if len(d) < self.cloud_zalign_min:
            return None
        dz = float(np.median(d))
        self.stats['cloud_dz_raw'] = round(dz, 4)
        mx = getattr(self, 'cloud_zalign_max', 0.0)
        return None if mx > 0 and abs(dz) > mx else dz

    def fuse_world(self, pw, var, tnow):
        """fuse odom-frame points (N, 3) with per-point variance into h / v: highest point and lowest variance per
        cell and frame, then the same 1D Kalman + gate rule as on_depth. -> number of cells updated."""
        ix = np.floor((pw[:, 0] - self.ox) / self.res).astype(np.int64)
        iy = np.floor((pw[:, 1] - self.oy) / self.res).astype(np.int64)
        inb = (ix >= 0) & (ix < self.N) & (iy >= 0) & (iy < self.N)
        if not inb.any():
            return 0
        flat = iy[inb] * self.N + ix[inb]
        z, var = pw[inb, 2], var[inb]
        # per-cell max / min without N*N scratch arrays (sort by cell, reduce at the run starts)
        o = np.lexsort((-z, flat))           # cell ascending, z descending: the first of each run is the max
        fs = flat[o]
        start = np.r_[0, np.nonzero(np.diff(fs))[0] + 1]
        cells, zm = fs[start], z[o][start]
        vm = np.minimum.reduceat(var[o], start)
        if self.last_t is not None:
            self.v += self.q_time * max(0.0, tnow - self.last_t)
        self.last_t = tnow if self.last_t is None else max(self.last_t, tnow)
        hf, vf = self.h.reshape(-1), self.v.reshape(-1)
        h0, v0 = hf[cells], vf[cells]
        new = ~np.isfinite(h0)
        gate = np.maximum(self.gate_sigma * np.sqrt(np.where(new, 0, v0) + vm), self.gate_min)
        reset = new | (np.abs(zm - h0) > gate)
        hf[cells] = np.where(reset, zm, (vm * h0 + v0 * zm) / (v0 + vm))
        vf[cells] = np.where(reset, vm, v0 * vm / (v0 + vm))
        return int(len(cells))

    # ------------------------------------------------------------------ vegetation (grass fix, vegetation_layer.py)
    # Separate from the fusion / output code on purpose (merge-friendly). The camera (and lidar) see the TOP of tall
    # grass; the max-height map read meadows as walls and steps. vegetation_layer keeps per-cell porosity evidence
    # (lowest hit, rays passing through the column, hit dispersion) and gives the support surface the layers are
    # computed on. /terrain/wheel_states (terrain_proprioception.py) confirms vegetation cells (veg 2) or marks them
    # impassable for THIS motor (veg 3) when the wheels stall at the torque limit inside vegetation.
    def setup_vegetation(self):
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.veg = None
        self.veg_event = None
        if not P('veg_enabled', True):
            self.get_logger().info('vegetation layer off: max-height map')
            return
        model_keys = {'veg_wheel_radius': 'wheel_radius', 'veg_mass_kg': 'vehicle_mass_kg'}   # 0: motor_model.yaml
        params = {k: P(k, 0.0 if k in model_keys else v) for k, v in VL.DEFAULTS.items() if k.startswith('veg_')}
        mm = self.veg_motor_model(P('veg_motor_model_config', ''))
        for k, yk in model_keys.items():
            if params[k] <= 0:
                params[k] = float(mm[yk]) if yk in mm else VL.DEFAULTS[k]
        params['half_length'] = P('veg_half_length', VL.DEFAULTS['half_length'])
        params['half_width'] = P('veg_half_width', VL.DEFAULTS['half_width'])
        self.veg_clouds = P('veg_use_clouds', True)          # lidar clouds add porosity evidence too
        self.veg_wheel_period = 1.0 / max(P('veg_wheel_rate', 10.0), 0.1)
        self.veg_last_wheel = -1e9
        self.veg = VL.VegetationLayer(self.N, self.res, params)
        self.veg_rgb = self.veg_rgb_K = None                  # colour cue: latest colour image + its intrinsics
        self.veg_col_dt = P('veg_colour_max_dt', 0.15)        # s between the depth and the colour frame (at most)
        if params['veg_colour']:
            self.create_subscription(Image, P('veg_colour_topic', '/camera/image_raw'), self.on_veg_rgb,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, P('veg_colour_info_topic', '/camera/camera_info'),
                                     lambda m: setattr(self, 'veg_rgb_K', (m.header.frame_id, list(m.k))),
                                     qos_profile_sensor_data)
        # rear-camera colour for the lidar hits (Y2b v9, 25 Dec; opt-in, default off): reversing, the rear L2 is the only
        # sensor on the travel side and gives no colour; its hits projected into the rear IMX219 image (camera_rear,
        # spawn: not in drop_sensors) get the forward camera's colour test -> vegetation confirmed / solids vetoed there too
        self.veg_rear_rgb = self.veg_rear_K = None
        self.veg_rear_T = None                                # base -> rear optical frame (static), looked up once
        self.veg_rear_on = P('veg_rear_colour', False)
        self.veg_rear_dt = P('veg_rear_max_dt', 0.3)         # s between the cloud and the rear image (at most; the hits
        #                                                       are projected with the base pose AT THE IMAGE stamp)
        self.veg_rear_rmin = P('veg_rear_min_range', 0.5)    # m from the camera (horizontal): closer hits get no colour
        #   (the bumper / rear wheels / lift legs below the camera can cover them in the image; not in the lidar hits)
        self.veg_rear_frame = P('veg_rear_frame', 'camera_rear_optical_frame')
        if self.veg_rear_on:
            self.create_subscription(Image, P('veg_rear_topic', '/camera_rear/image_raw'),
                                     lambda m: setattr(self, 'veg_rear_rgb', m) if m.encoding in ('rgb8', 'bgr8') else None,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, P('veg_rear_info_topic', '/camera_rear/camera_info'),
                                     lambda m: setattr(self, 'veg_rear_K', (m.header.frame_id, list(m.k))),
                                     qos_profile_sensor_data)
            self.get_logger().info('vegetation: rear-camera colour for the lidar hits ON')
        self.pub_veg = self.create_publisher(String, '/elevation_map/vegetation', 2)
        self.create_subscription(String, P('veg_wheel_topic', '/terrain/wheel_states'), self.on_wheel_states, 10)
        # per-wheel torque straight from the motor model when it runs (sim): tau_load / tau_avail / limited and the
        # model's mass, so 'impassable for this motor' follows motor_model.yaml's variant with no motor constants here
        self.veg_motor = None
        self.create_subscription(String, P('veg_motor_state_topic', '/motor_model/state'),
                                 lambda m: setattr(self, 'veg_motor', (self.get_clock().now().nanoseconds * 1e-9, m.data)), 10)
        self.get_logger().info('vegetation layer on: layers on the support surface, extra fields ' + ' '.join(VL.VEG_FIELDS))

    def veg_motor_model(self, path):
        """motor_model 'motor_model:' block (wheel radius, vehicle mass) of swerve_sim_env motor_model.yaml, or {}.
        The stall test itself needs no motor constants: /terrain/wheel_states load = tau_load / tau_avail and
        torque_saturated come from the motor model at the current speed (terrain_proprioception)."""
        try:
            import yaml
            if not path or not os.path.exists(path):
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'masqiller_models',
                                    'motor_model.yaml')
            mm = dict(yaml.safe_load(open(path))['motor_model'])
            self.get_logger().info(f"vegetation: wheel radius {mm.get('wheel_radius')} m, mass "
                                   f"{mm.get('vehicle_mass_kg')} kg, motor {mm.get('variant')} ({path})")
            return mm
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'vegetation: motor_model.yaml not read ({e}): built-in wheel radius / mass')
            return {}

    def on_veg_rgb(self, m):
        if m.encoding in ('rgb8', 'bgr8'):
            self.veg_rgb = m

    def veg_colour(self, cam, pw):
        """per-hit colour flags (vegetation_layer.colour_flags) from the latest colour image, or None (no image, other
        frame, too old). cam = (depth header, Rw, tw, Rbc, tbc) of the depth frame the hits pw (odom) came from."""
        m, K = self.veg_rgb, self.veg_rgb_K
        if cam is None or m is None or K is None or K[0] != cam[0].frame_id or m.header.frame_id != cam[0].frame_id:
            return None
        if abs((Time.from_msg(m.header.stamp) - Time.from_msg(cam[0].stamp)).nanoseconds * 1e-9) > self.veg_col_dt:
            return None
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        _, Rw, tw, Rbc, tbc = cam[:5]
        pc = ((pw - tw) @ Rw - tbc) @ Rbc          # odom -> base -> optical (same optical frame as the depth image)
        return self.veg.colour_flags(rgb, K[1], pc)

    def veg_rear_colour(self, stamp, pw, Rw, tw):
        """per-hit rear-camera colour flags (VegetationLayer.rear_colour_flags) for odom hits pw of a cloud taken at
        stamp with base pose (Rw, tw: lift included), or None (off, no image / intrinsics, too old, no TF)."""
        if not self.veg_rear_on or self.veg is None or not len(pw):
            return None
        m, K = self.veg_rear_rgb, self.veg_rear_K
        if m is None or K is None:
            self.stats['veg_rear'] = 'no image'
            return None
        if abs((Time.from_msg(m.header.stamp) - stamp).nanoseconds * 1e-9) > self.veg_rear_dt:
            self.stats['veg_rear'] = 'old image'
            return None
        if self.veg_rear_T is None:
            try:
                tr = self.tfb.lookup_transform(self.base_frame, m.header.frame_id or self.veg_rear_frame, Time()).transform
            except Exception as e:  # noqa: BLE001
                self.get_logger().warning(f'rear colour: no TF to {m.header.frame_id} ({e})', throttle_duration_sec=10.0)
                return None
            self.veg_rear_T = (quat_to_R(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w),
                               np.array([tr.translation.x, tr.translation.y, tr.translation.z]))
        Rbc, tbc = self.veg_rear_T
        tbc = self.lift_offset(tbc)          # the camera rides on the lifted body too
        ist = Time.from_msg(m.header.stamp)
        if abs((ist - stamp).nanoseconds) > 20_000_000:       # > 20 ms apart: the base pose at the image time
            try:
                tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, ist).transform
                q = tb.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                r, p = self.rp if self.use_att else (0.0, 0.0)
                Rw, tw = rpy_to_R(r, p, yaw), np.array([tb.translation.x, tb.translation.y, self.z + tb.translation.z])
            except Exception:  # noqa: BLE001   (TF not there yet for the image time: the cloud's pose if close)
                if abs((ist - stamp).nanoseconds) > 100_000_000:
                    self.stats['veg_rear'] = 'no pose at image time'
                    return None
        rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        pb = (pw - tw) @ Rw                  # odom -> base (at the image time)
        pc = (pb - tbc) @ Rbc                # base -> rear optical
        col = self.veg.rear_colour_flags(rgb, K[1], pc)
        col[np.hypot(pb[:, 0] - tbc[0], pb[:, 1] - tbc[1]) < self.veg_rear_rmin] = -1
        self.stats['veg_rear'] = int((col >= 0).sum())
        return col

    def veg_observe(self, origin, pw, d, var, sigma_range, tnow, cam=None, cloud=False, col=None, rear=False):
        """porosity evidence of one fused frame (pw odom hits, d ranges, var height variances, origin = sensor;
        cam: depth-frame context for the colour cue)."""
        if self.veg is None or not len(pw):
            return
        t0 = time.perf_counter()
        self.veg.sync(self.ox, self.oy)
        if col is None:
            col = self.veg_colour(cam, pw)
        else:
            col = col[:len(pw)] if len(col) >= len(pw) else None
        self.stats['veg_colour'] = col is not None
        tex = None
        if cam is not None and len(cam) > 5 and getattr(self, 'depth_K', None) is not None and self.veg.P['veg_texture']:
            _, Rw, tw, Rbc, tbc, img = cam
            tex = self.veg.texture_resid(img, self.depth_K, ((pw - tw) @ Rw - tbc) @ Rbc)   # scale-free (mm or m)
        self.veg.observe(self.h, origin, pw, d, var, sigma_range, tnow, col, tex, cloud=cloud, rear=rear)
        self.stats['veg_ms'] = round((time.perf_counter() - t0) * 1e3, 1)

    def veg_support(self, r0, r1, c0, c1):
        """-> (height grid the layers are computed on, full-size extra layers or None)."""
        if self.veg is None:
            return self.h, None
        t0 = time.perf_counter()
        self.veg.sync(self.ox, self.oy)
        s, ex = self.veg.support(self.h, r0, r1, c0, c1)
        hs = self.h.copy()
        hs[r0:r1, c0:c1] = s
        full = {}
        for k, a in ex.items():
            f = np.full_like(self.h, np.nan)
            f[r0:r1, c0:c1] = a
            full[k] = f
        self.stats['veg_support_ms'] = round((time.perf_counter() - t0) * 1e3, 1)
        return hs, full

    def veg_extend(self, msg, arr, known, ex):
        """append the vegetation fields to the cells cloud and publish /elevation_map/vegetation."""
        if ex is None:
            return
        cols = np.stack([ex[k][known] for k in VL.VEG_FIELDS], 1).astype(np.float32)
        a = np.ascontiguousarray(np.concatenate([arr, cols], 1))
        names = [f.name for f in msg.fields] + list(VL.VEG_FIELDS)
        msg.fields = [PointField(name=f, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, f in enumerate(names)]
        msg.point_step = 4 * len(names)
        msg.row_step = msg.point_step * msg.width
        msg.data = a.tobytes()
        v = cols[:, 2]
        info = dict(self.veg.summary(), cells_veg=int((v == VL.STATE_VEG).sum()), cells_ok=int((v == VL.STATE_OK).sum()),
                    cells_block=int((v == VL.STATE_BLOCK).sum()), last_event=self.veg_event)
        self.stats['veg'] = {k: info[k] for k in ('porous', 'kept_solid', 'cells_ok', 'cells_block')}
        self.pub_veg.publish(String(data=json.dumps(info)))

    def veg_use_motor_state(self, ws, t):
        """replace the per-wheel torque / load / saturation of wheel_states with /motor_model/state (fresh < 0.5 s)."""
        if self.veg_motor is None or t - self.veg_motor[0] > 0.5 or not ws.get('wheels'):
            ws['torque_from'] = 'wheel_states'
            return
        try:
            ms = json.loads(self.veg_motor[1])
            tl, ta, lim = ms['tau_load'], ms['tau_avail'], ms['limited']
            for i, w in enumerate(ws['wheels'][:4]):
                w['torque'] = float(tl[i])
                w['load'] = abs(float(tl[i])) / float(ta[i]) if float(ta[i]) > 1e-3 else 1.0
                w['torque_saturated'] = bool(lim[i])
            if ms.get('mass_kg'):
                self.veg.P['veg_mass_kg'] = float(ms['mass_kg'])
            ws['torque_from'] = 'motor_model'
        except (KeyError, IndexError, TypeError, ValueError):
            ws['torque_from'] = 'wheel_states'

    def on_wheel_states(self, m):
        now = self.get_clock().now().nanoseconds * 1e-9     # sim time with use_sim_time
        if now < self.veg_last_wheel - 1.0:
            self.veg_last_wheel = -1e9
        if self.veg is None or now - self.veg_last_wheel < self.veg_wheel_period - 1e-3:
            return
        self.veg_last_wheel = now
        try:
            ws = json.loads(m.data)
            tb = self.tfb.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except Exception:  # noqa: BLE001
            return
        q = tb.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = self.get_clock().now().nanoseconds * 1e-9
        self.veg_use_motor_state(ws, t)
        self.veg.sync(self.ox, self.oy)
        ev = self.veg.on_wheels(t, (tb.translation.x, tb.translation.y, yaw), ws)
        if ev:
            self.veg_event = dict(ev, t=round(t, 2), x=round(tb.translation.x, 2), y=round(tb.translation.y, 2))
            if ev['kind'] == 'impassable':
                self.get_logger().warning(ev['reason'])
            else:
                self.get_logger().info(ev['reason'])

    # ------------------------------------------------------------------ layers + output
    def layers(self, h):
        r = self.res
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            gx = np.full_like(h, np.nan)
            gy = np.full_like(h, np.nan)
            gx[:, 1:-1] = (h[:, 2:] - h[:, :-2]) / (2 * r)
            gy[1:-1, :] = (h[2:, :] - h[:-2, :]) / (2 * r)
            k = self.slope_win
            wgx = windows(gx, k)
            support = np.isfinite(wgx).sum(2)
            gxm = win_nanmedian(wgx)
            gym = win_nanmedian(windows(gy, k))
            g = np.hypot(gxm, gym)
            slope = np.degrees(np.arctan(g))
            # directional step: drop from this cell to the lower of the next 1-2 cells in the same direction (8
            # directions), minus the rise the median gradient explains. Only the HIGH side of an edge is marked,
            # so the band is one cell (the symmetric 3x3 max-min also marked the floor cell beyond the face cell).
            gxa, gya = np.nan_to_num(gxm), np.nan_to_num(gym)
            step = np.full_like(h, np.nan)
            known = np.isfinite(h)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                for k in (1, 2):
                    nb = shift(h, dx * k, dy * k)
                    expected = -(gxa * dx + gya * dy) * k * r   # drop a plane with the median gradient would give
                    d = (h - nb) - expected
                    ok = known & np.isfinite(nb)
                    step = np.where(ok, np.fmax(step, d), step)
            step = np.where(known, np.maximum(np.nan_to_num(step, nan=0.0), 0.0), np.nan)
            mean, cnt = box_nanmean(h, self.rough_win)
            det = h - mean
            m2, _ = box_nanmean(det * det, self.rough_win)
            rough = np.sqrt(m2)
        return gxm, gym, slope, step, rough, support.astype(float)

    def publish(self):
        if self.ox is None:
            return
        t0 = time.perf_counter()
        known = np.isfinite(self.h)
        rows, cols = np.nonzero(known.any(1))[0], np.nonzero(known.any(0))[0]
        if len(rows) == 0:
            return
        pad = self.slope_win
        r0, r1 = max(rows[0] - pad, 0), min(rows[-1] + pad + 1, self.N)
        c0, c1 = max(cols[0] - pad, 0), min(cols[-1] + pad + 1, self.N)
        full = [np.full_like(self.h, np.nan) for _ in range(6)]
        hs, vex = self.veg_support(r0, r1, c0, c1)   # self.h unless veg_enabled
        if self.height_median > 1:
            sub = hs[r0:r1, c0:c1]
            hs = hs.copy()
            with warnings.catch_warnings():
                warnings.simplefilter('ignore', RuntimeWarning)      # all-unknown windows stay NaN
                hs[r0:r1, c0:c1] = np.where(np.isfinite(sub), win_nanmedian(windows(sub, self.height_median)), np.nan)
        for f, a in zip(full, self.layers(hs[r0:r1, c0:c1])):
            f[r0:r1, c0:c1] = a
        gxm, gym, slope, step, rough, support = full
        self.grad = (gxm, gym, support, step, self.ox, self.oy)
        iy, ix = np.nonzero(known)
        n = len(iy)
        td = self.data_time()
        if td is None:
            return                           # nothing fused yet: no map rather than a map without a data time
        stamp = Time(nanoseconds=int(td * 1e9), clock_type=self.get_clock().clock_type).to_msg()
        arr = np.zeros((n, len(FIELDS)), dtype=np.float32)
        arr[:, 0] = self.ox + (ix + 0.5) * self.res
        arr[:, 1] = self.oy + (iy + 0.5) * self.res
        arr[:, 2] = hs[known]
        arr[:, 3] = self.v[known]
        for c, a in ((4, slope), (5, step), (6, rough), (7, gxm), (8, gym)):
            arr[:, c] = a[known]
        msg = PointCloud2()
        msg.header.frame_id, msg.header.stamp = self.map_frame, stamp
        msg.height, msg.width = 1, n
        msg.fields = [PointField(name=f, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, f in enumerate(FIELDS)]
        msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 4 * len(FIELDS), 4 * len(FIELDS) * n, False
        msg.data = arr.tobytes()
        self.veg_extend(msg, arr, known, vex)
        self.pub_cells.publish(msg)
        self.stats['layers_ms'] = round((time.perf_counter() - t0) * 1e3, 1)
        self.stats['cells_known'] = int(n)
        self.stats['base_z'] = round(self.z, 4)
        self.stats['roll_pitch_deg'] = [round(math.degrees(a), 2) for a in self.rp]
        if self.pub_grid.get_subscription_count():
            g = OccupancyGrid()
            g.header = msg.header
            g.info.resolution = float(self.res)
            g.info.width = g.info.height = self.N
            g.info.origin.position.x, g.info.origin.position.y = float(self.ox), float(self.oy)
            g.info.origin.orientation.w = 1.0
            v = np.clip((self.h - self.vis_min) / (self.vis_max - self.vis_min) * 100, 0, 100)
            g.data = np.where(known, v, -1).astype(np.int8).reshape(-1).tolist()
            self.pub_grid.publish(g)
        self.pub_stats.publish(String(data=json.dumps(self.stats)))


def main():
    rclpy.init()
    n = ElevationMapper()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGINT shuts the context down while a publish timer is mid-call: rclpy then raises RCLError ('publisher's
        # context is invalid') instead of ExternalShutdownException (F5 run 25 Dec; same pattern as change_reasons/09)
        if rclpy.ok():
            raise                      # a real error while running: keep the traceback
    finally:
        try:
            n.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
