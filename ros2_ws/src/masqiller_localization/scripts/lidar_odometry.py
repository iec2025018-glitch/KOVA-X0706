#!/usr/bin/env python3
"""2D lidar odometry for masqiller (RPLIDAR A1M8, /scan): point-to-line ICP against a local keyframe map, numpy + cv2.

Per scan (5.5 Hz, 1450 beams):
  1. ranges -> points in base_footprint (laser extrinsic from TF, else parameters); invalid / out-of-band beams dropped;
  2. motion-distortion correction (deskew): beam i is taken at t_i = stamp + i * time_increment (from the message; a
     driver that leaves it 0 can be overridden by assume_scan_time). Each point is moved into the base frame at the
     header stamp with the body twist over the sweep: vx, vy from twist_topic (wheel odometry), wz from the gyro
     (imu_topic, samples integrated over the sweep). In Gazebo the gpu_lidar renders a scan instantaneously, so this
     only matters on the real sensor (180 ms sweep: 0.5 rad/s -> 5 deg of skew) or with scans distorted on purpose;
  3. voxel downsampling (mean per 5 cm cell); map line normals by PCA over the k nearest map points (planarity check);
  4. Gauss-Newton point-to-line ICP (Censi-style residual n_j . (R p_i + t - m_j)), nearest neighbours from an exact
     cv2.flann KD-tree over the local map, Cauchy weights, shrinking correspondence gate; initial guess = previous
     pose + odometry/gyro prediction;
  5. local map = last `map_keyframes` keyframes (new one after keyframe_dist / keyframe_angle), voxel-merged;
  6. covariance: sigma^2 (J^T W J)^-1 with sigma^2 from the weighted residuals (floored at the range noise), times
     cov_scale (calibrated against ground truth in sim). Degeneracy: eigen-decomposition of the translation block of
     the normalised information matrix; a direction with eigenvalue < degenerate_eig (long corridor: along the
     walls; one wall; a single post) gets degenerate_var added, so the EKF learns nothing along it. Too few matched
     points (open field), low inlier ratio or no convergence -> no output for that scan (counted in /info).

Output: nav_msgs/Odometry on out_topic (default /lidar_odom): pose = integrated scan pose in lidar_odom_frame
(covariance = per-scan registration covariance), twist = body velocity between consecutive scans (child frame
base_footprint) with covariance (Sigma_k + Sigma_k-1) / dt^2 * cov_scale. The fused EKF (ekf_fused.yaml) takes the
pose (x, y, yaw, absolute) and vx, vy: lidar_odom_frame is then the EKF's odom frame, and init_pose_topic (the EKF
output, nav_msgs/Odometry in that frame) gives the start pose: the first keyframe waits up to init_pose_timeout s
of scans for it, then starts at the last pose received (0 if none). Empty init_pose_topic = start at 0.
out_topic/info: String JSON (timing, points, inliers, eigenvalues, flags).
Outage restart (opt-in, reseed_gap_s > 0; 12 Dec, SLIP_LOCALISATION_12DEC.md): after reseed_gap_s s without a
registered scan (open field: few_points / few_matches) the keyframe map is stale and the prediction (current twist x
the whole gap) meaningless; on the island a 100 s outage ended with a match of pitch-induced ground strikes against
the spawn keyframe and a 12 m pose jump that the EKF's pose gate let through. With reseed_gap_s set, the map is
dropped and LO restarts from the latest init_pose_topic pose (the EKF), i.e. a fresh, consistent start.
`--selftest` runs the core on synthetic scans (room, corridor, open field).
"""
import json
import math
import sys
import time
from collections import deque

import cv2
import numpy as np

DEFAULTS = dict(
    range_min=0.20, range_max=11.0,
    laser_xyyaw=[-0.06, 0.0, 0.0],           # laser_link in base_footprint (used if TF is not available)
    assume_scan_time=0.0,                    # s: sweep time when the driver leaves time_increment = 0 (0 = instant)
    deskew=True,
    voxel=0.05,                              # m, scan and map downsampling
    normal_k=10, planarity_max=0.15,
    map_keyframes=8, keyframe_dist=0.30, keyframe_angle=0.17,
    max_iter=25, corr_dist0=0.6, corr_dist_min=0.15, cauchy_c=0.06,
    eps_trans=1e-4, eps_rot=1e-4,
    min_points=80, min_inlier_ratio=0.45,
    range_sigma=0.02,                        # m, floor of the residual sigma (A1M8 ~1 %, sim noise 0.02)
    cov_scale=4.0,                           # Hessian covariance -> honest covariance (calibrated in sim)
    degenerate_eig=0.02,                     # normalised translation information below this = degenerate direction
    degenerate_var=4.0,                      # m^2 added along a degenerate direction (per scan pose)
    max_speed=2.0, max_rate=3.0,             # sanity: reject estimates faster than these (m/s, rad/s)
)


def _rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def voxel_down(p, res):
    """mean point per res x res cell."""
    if len(p) == 0:
        return p
    key = np.floor(p / res).astype(np.int64)
    k = key[:, 0] * 1000003 + key[:, 1]
    _, inv, cnt = np.unique(k, return_inverse=True, return_counts=True)
    out = np.zeros((len(cnt), 2))
    np.add.at(out, inv.ravel(), p)
    return out / cnt[:, None]


def map_normals(p, index, k, planarity_max):
    """normals of a 2D point set by PCA over the k nearest neighbours (exact KD-tree). Returns normals, good mask."""
    idx, _ = index.knnSearch(p.astype(np.float32), int(k), params={})
    q = p[idx]                                   # (N, k, 2)
    dq = q - q.mean(axis=1, keepdims=True)
    sxx = (dq[..., 0] ** 2).sum(1)
    syy = (dq[..., 1] ** 2).sum(1)
    sxy = (dq[..., 0] * dq[..., 1]).sum(1)
    tr = sxx + syy
    det = sxx * syy - sxy * sxy
    disc = np.sqrt(np.maximum(tr * tr / 4 - det, 0))
    lmin = tr / 2 - disc
    lmax = tr / 2 + disc
    # eigenvector of lmin: (sxy, lmin - sxx), or an axis when sxy == 0
    nx = np.where(np.abs(sxy) > 1e-12, sxy, np.where(sxx < syy, 1.0, 0.0))
    ny = np.where(np.abs(sxy) > 1e-12, lmin - sxx, np.where(sxx < syy, 0.0, 1.0))
    nn = np.maximum(np.hypot(nx, ny), 1e-12)
    nrm = np.column_stack([nx / nn, ny / nn])
    # planar enough and not spread over a big gap (k neighbours within ~0.6 m)
    good = (lmin <= planarity_max * np.maximum(lmax, 1e-12)) & (lmax < 0.6 ** 2 * k / 12 * 4)
    return nrm, good


class LidarOdomCore:
    def __init__(self, **kw):
        self.P = dict(DEFAULTS)
        self.P.update({k: v for k, v in kw.items() if v is not None})
        self.pose = np.zeros(3)          # current scan pose in the LO frame (x, y, yaw)
        self.cov = np.diag([1e-6, 1e-6, 1e-6])
        self.kf = deque(maxlen=int(self.P['map_keyframes']))
        self.kf_pose = None
        self.index = None
        self.map_p = None
        self.map_n = None
        self.t_prev = None
        self.v_prev = np.zeros(3)
        self.stats = dict(scans=0, published=0, rejected={})
        self.lx, self.ly, self.lyaw = self.P['laser_xyyaw']

    # ------------------------------------------------------------------ helpers
    def _reject(self, why):
        self.stats['rejected'][why] = self.stats['rejected'].get(why, 0) + 1
        return dict(ok=False, why=why)

    def _rebuild_map(self):
        p = voxel_down(np.concatenate(list(self.kf)), self.P['voxel'])
        idx = cv2.flann_Index(p.astype(np.float32), dict(algorithm=4, leaf_max_size=10))
        k = min(int(self.P['normal_k']), len(p))
        n, good = map_normals(p, idx, k, self.P['planarity_max'])
        # only points with a reliable line normal are matched against
        self.map_p, self.map_n = p[good].astype(np.float32), n[good]
        self.index = cv2.flann_Index(self.map_p, dict(algorithm=4, leaf_max_size=10)) if good.sum() > 10 else None

    def prepare(self, ranges, angle_min, angle_inc, time_inc, twist):
        """ranges -> points in base at the stamp. twist = (vx, vy, wz) over the sweep (deskew)."""
        P = self.P
        r = np.asarray(ranges, float)
        a = angle_min + angle_inc * np.arange(len(r)) + self.lyaw
        valid = np.isfinite(r) & (r > P['range_min']) & (r < P['range_max'])
        rr = np.where(valid, r, 1.0)
        p = np.column_stack([self.lx + rr * np.cos(a), self.ly + rr * np.sin(a)])
        ti = time_inc if time_inc > 0 else (P['assume_scan_time'] / max(len(r) - 1, 1))
        if P['deskew'] and ti > 0 and twist is not None:
            tau = ti * np.arange(len(r))              # time since the stamp
            vx, vy, wz = twist
            th = wz * tau
            c, s = np.cos(th), np.sin(th)
            # base(t_i) relative to base(stamp): constant twist; first-order position (sweep << 1 s)
            px = c * p[:, 0] - s * p[:, 1] + vx * tau
            py = s * p[:, 0] + c * p[:, 1] + vy * tau
            p = np.column_stack([px, py])
        return p[valid]

    # ------------------------------------------------------------------ main
    def process(self, t, ranges, angle_min, angle_inc, time_inc=0.0, twist=None, dpose_pred=None):
        """t: scan stamp (s); twist: body (vx, vy, wz) for deskew; dpose_pred: predicted body motion since the last
        scan (dx, dy, dyaw in the previous body frame) from odometry/gyro, or None (constant velocity)."""
        P = self.P
        t0 = time.perf_counter()
        self.stats['scans'] += 1
        pts = self.prepare(ranges, angle_min, angle_inc, time_inc, twist)
        if len(pts) < P['min_points']:
            return self._reject('few_points')
        sp = voxel_down(pts, P['voxel'])
        if len(sp) < P['min_points']:
            return self._reject('few_points')
        if self.index is None:
            self._add_keyframe(sp, self.pose)
            self.t_prev = t
            return dict(ok=False, why='init')
        dt = t - self.t_prev
        if dt <= 0:
            return self._reject('time')
        # prediction
        if dpose_pred is None:
            dpose_pred = self.v_prev * dt
        R0 = _rot(self.pose[2])
        guess = np.array([*(self.pose[:2] + R0 @ np.asarray(dpose_pred[:2])), self.pose[2] + dpose_pred[2]])
        x, H, info = self._icp(sp, guess)
        if x is None:
            return self._reject(info)
        # covariance of this scan pose w.r.t. the map
        Hn = H / max(info['n_in'], 1)
        ht = Hn[:2, :2]
        ev, evec = np.linalg.eigh(ht)
        sig2 = max(info['sigma2'], P['range_sigma'] ** 2)
        Hreg = H + np.eye(3) * 1e-9 * max(np.trace(H), 1.0)
        C = sig2 * np.linalg.inv(Hreg) * P['cov_scale']
        degenerate = []
        for k in range(2):
            if ev[k] < P['degenerate_eig']:
                v = evec[:, k]
                C[:2, :2] += P['degenerate_var'] * np.outer(v, v)
                degenerate.append([round(float(v[0]), 3), round(float(v[1]), 3)])
        if Hn[2, 2] < P['degenerate_eig'] * 0.25:
            C[2, 2] += 1.0
            degenerate.append('yaw')
        # relative motion in the previous scan's body frame
        dxy = _rot(-self.pose[2]) @ (x[:2] - self.pose[:2])
        dyaw = math.atan2(math.sin(x[2] - self.pose[2]), math.cos(x[2] - self.pose[2]))
        v = np.array([dxy[0], dxy[1], dyaw]) / dt
        if math.hypot(v[0], v[1]) > P['max_speed'] or abs(v[2]) > P['max_rate']:
            return self._reject('too_fast')
        # twist covariance in the current body frame: (C_k + C_k-1) rotated, / dt^2
        Rb = np.eye(3)
        Rb[:2, :2] = _rot(-x[2])
        Cd = Rb @ (C + self.cov) @ Rb.T / (dt * dt)
        self.pose, self.cov, self.t_prev = x, C, t
        self.v_prev = v
        # keyframe?
        dk = _rot(-self.kf_pose[2]) @ (x[:2] - self.kf_pose[:2])
        dka = abs(math.atan2(math.sin(x[2] - self.kf_pose[2]), math.cos(x[2] - self.kf_pose[2])))
        new_kf = (np.linalg.norm(dk) > P['keyframe_dist'] or dka > P['keyframe_angle']) and not degenerate
        if new_kf:
            self._add_keyframe(sp, x)
        self.stats['published'] += 1
        return dict(ok=True, pose=x.copy(), pose_cov=C, twist=v, twist_cov=Cd, dt=dt, n=len(sp), n_in=info['n_in'],
                    inlier_ratio=info['ratio'], iters=info['iters'], sigma=math.sqrt(sig2), eig=ev.tolist(),
                    eig_yaw=float(Hn[2, 2]), degenerate=degenerate, keyframe=new_kf,
                    ms=(time.perf_counter() - t0) * 1e3)

    def _add_keyframe(self, p, pose):
        R = _rot(pose[2])
        self.kf.append((p @ R.T) + pose[:2])
        self.kf_pose = pose.copy()
        self._rebuild_map()

    def _icp(self, sp, guess):
        P = self.P
        x = guess.copy()
        gate = P['corr_dist0']
        c2 = P['cauchy_c'] ** 2
        q32 = np.empty_like(sp, dtype=np.float32)
        H = None
        it = 0
        for it in range(int(P['max_iter'])):
            R = _rot(x[2])
            q = sp @ R.T + x[:2]
            q32[:] = q
            idx, d2 = self.index.knnSearch(q32, 1, params={})
            idx = idx[:, 0]
            d = np.sqrt(np.maximum(d2[:, 0], 0))
            sel = d < gate
            n_in = int(sel.sum())
            if n_in < P['min_points']:
                return None, None, 'few_matches'
            m = self.map_p[idx[sel]]
            nn = self.map_n[idx[sel]]
            qs = q[sel]
            ps = sp[sel]
            r = ((qs - m) * nn).sum(1)
            # d(R p)/dyaw = [-s -c; c -s] p
            c, s = math.cos(x[2]), math.sin(x[2])
            dRp = np.column_stack([-s * ps[:, 0] - c * ps[:, 1], c * ps[:, 0] - s * ps[:, 1]])
            J = np.column_stack([nn[:, 0], nn[:, 1], (nn * dRp).sum(1)])
            w = 1.0 / (1.0 + r * r / c2)
            Jw = J * w[:, None]
            H = J.T @ Jw
            g = Jw.T @ r
            # solution remapping (Zhang & Singh 2016): no update along directions the scan cannot observe
            # (corridor axis, ...), so they keep the odometry prediction instead of drifting with the noise
            ev, V = np.linalg.eigh(H)
            keep = ev > P['degenerate_eig'] * n_in
            if not keep.any():
                return None, None, 'singular'
            dx = -(V[:, keep] / ev[keep]) @ (V[:, keep].T @ g)
            x = x + dx
            gate = max(P['corr_dist_min'], gate * 0.7)
            if abs(dx[0]) + abs(dx[1]) < P['eps_trans'] and abs(dx[2]) < P['eps_rot'] and gate <= P['corr_dist_min']:
                break
        ratio = n_in / len(sp)
        if ratio < P['min_inlier_ratio']:
            return None, None, 'low_inliers'
        wsum = float(w.sum())
        sigma2 = float((w * r * r).sum() / max(wsum - 3.0, 1.0))
        return x, H, dict(n_in=n_in, ratio=ratio, iters=it + 1, sigma2=sigma2)


# ------------------------------------------------------------------------------------------------ ROS node
def main():
    import rclpy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String

    class LidarOdometry(Node):
        def __init__(self):
            super().__init__('lidar_odometry')
            p = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
            kw = {k: p(k, v) for k, v in DEFAULTS.items()}
            self.core = LidarOdomCore(**kw)
            self.frame = p('lidar_odom_frame', 'lidar_odom')
            self.base = p('base_frame', 'base_footprint')
            self.out = p('out_topic', '/lidar_odom')
            self.use_tf = p('use_tf', True)
            self.seed_topic = p('init_pose_topic', '')
            self.seed_timeout = p('init_pose_timeout', 2.0)
            self.seed, self.seed_wait, self.seed_done = None, None, not self.seed_topic
            self.reseed_gap = float(p('reseed_gap_s', 0.0))     # 0 = off (old behaviour)
            self.t_ok = None
            self.n_reseed = 0
            if self.seed_topic:
                self.create_subscription(Odometry, self.seed_topic, self.on_seed, 10)
            self.pub = self.create_publisher(Odometry, self.out, 10)
            self.pub_info = self.create_publisher(String, self.out + '/info', 10)
            self.twist = None
            self.gyro = deque(maxlen=400)
            self.tf_done = not self.use_tf
            self.create_subscription(LaserScan, p('scan_topic', '/scan'), self.on_scan, qos_profile_sensor_data)
            tt = p('twist_topic', '/odom_slip')
            if tt:
                self.create_subscription(Odometry, tt, self.on_twist, 20)
            it = p('imu_topic', '/imu/data_fused')
            if it:
                self.create_subscription(Imu, it, self.on_imu, qos_profile_sensor_data)
            if self.use_tf:
                import tf2_ros
                self.buf = tf2_ros.Buffer()
                self.tfl = tf2_ros.TransformListener(self.buf, self)
            self.cpu = deque(maxlen=200)
            self.get_logger().info(f'lidar_odometry: twist {tt or "none"}, imu {it or "none"} -> {self.out}')

        @staticmethod
        def st(m):
            return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

        def on_twist(self, m):
            self.twist = (self.st(m), m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z)

        def on_imu(self, m):
            self.gyro.append((self.st(m), m.angular_velocity.z))

        def on_seed(self, m):
            if m.header.frame_id.lstrip('/') != self.frame.lstrip('/'):
                self.get_logger().warning(f'lidar_odometry: {self.seed_topic} is in {m.header.frame_id}, not '
                                       f'{self.frame}: not used as the start pose', throttle_duration_sec=10.0)
                return
            q = m.pose.pose.orientation
            self.seed = (m.pose.pose.position.x, m.pose.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

        def seeded(self, t):
            """True once the start pose is set (from init_pose_topic, or 0 after init_pose_timeout s of scans)."""
            if self.seed_done:
                return True
            if self.seed is None:
                self.seed_wait = t if self.seed_wait is None else self.seed_wait
                if t - self.seed_wait < self.seed_timeout:
                    return False
                self.get_logger().warning(f'lidar_odometry: no {self.seed_topic} after {self.seed_timeout} s, '
                                       f'starting at 0 in {self.frame}')
            else:
                self.core.pose = np.array(self.seed, float)
                self.get_logger().info(f'lidar_odometry: start pose from {self.seed_topic}: '
                                       f'({self.seed[0]:.3f}, {self.seed[1]:.3f}, {math.degrees(self.seed[2]):.1f} deg)')
            self.seed_done = True
            return True

        def gyro_mean(self, t0, t1):
            g = [w for (t, w) in self.gyro if t0 <= t <= t1]
            return sum(g) / len(g) if g else None

        def lookup_laser(self, frame):
            import rclpy.time
            try:
                tr = self.buf.lookup_transform(self.base, frame, rclpy.time.Time()).transform
            except Exception as e:  # noqa: BLE001
                self.get_logger().info(f'lidar_odometry: waiting for TF {self.base} <- {frame} ({e})',
                                       throttle_duration_sec=5.0)
                return False
            q = tr.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            c = self.core
            c.lx, c.ly, c.lyaw = tr.translation.x, tr.translation.y, yaw
            self.get_logger().info(f'lidar_odometry: laser at ({c.lx:.3f}, {c.ly:.3f}, {math.degrees(yaw):.1f} deg)')
            return True

        def on_scan(self, m):
            t = self.st(m)
            if not self.tf_done:
                self.tf_done = self.lookup_laser(m.header.frame_id)
                if not self.tf_done:
                    return
            if not self.seeded(t):
                return
            if self.reseed_gap > 0 and self.core.index is not None and self.t_ok is not None \
                    and t - self.t_ok > self.reseed_gap:
                c = self.core
                c.kf.clear()
                c.index, c.kf_pose, c.t_prev, c.v_prev = None, None, None, np.zeros(3)
                if self.seed_topic and self.seed is not None:
                    c.pose = np.array(self.seed, float)
                self.n_reseed += 1
                self.get_logger().warning(
                    f'lidar_odometry: no registered scan for {t - self.t_ok:.1f} s: map dropped, restart from '
                    f'{"the " + self.seed_topic + " pose" if self.seed_topic and self.seed is not None else "the last pose"}'
                    f' (restart {self.n_reseed})', throttle_duration_sec=5.0)
                self.t_ok = None
            c0 = time.thread_time()
            sweep = m.time_increment * (len(m.ranges) - 1) if m.time_increment > 0 else self.core.P['assume_scan_time']
            tw, pred = None, None
            if self.twist is not None and abs(t - self.twist[0]) < 0.5:
                wz = self.gyro_mean(t, t + max(sweep, 0.02))
                tw = (self.twist[1], self.twist[2], self.twist[3] if wz is None else wz)
                if self.core.t_prev is not None:
                    dt = t - self.core.t_prev
                    wzp = self.gyro_mean(self.core.t_prev, t)
                    wzp = tw[2] if wzp is None else wzp
                    pred = (tw[0] * dt, tw[1] * dt, wzp * dt)
            out = self.core.process(t, m.ranges, m.angle_min, m.angle_increment, m.time_increment, tw, pred)
            cpu = (time.thread_time() - c0) * 1e3
            self.cpu.append(cpu)
            info = dict(t=round(t, 3), ok=out['ok'], cpu_ms=round(cpu, 2),
                        cpu_ms_mean=round(sum(self.cpu) / len(self.cpu), 2))
            if out['ok'] or out.get('why') == 'init':
                self.t_ok = t
            if self.n_reseed:
                info['reseeds'] = self.n_reseed
            if not out['ok']:
                info['why'] = out['why']
                info['rejected'] = self.core.stats['rejected']
                self.pub_info.publish(String(data=json.dumps(info)))
                return
            x, C, v, Cv = out['pose'], out['pose_cov'], out['twist'], out['twist_cov']
            o = Odometry()
            o.header.stamp = m.header.stamp
            o.header.frame_id = self.frame
            o.child_frame_id = self.base
            o.pose.pose.position.x, o.pose.pose.position.y = float(x[0]), float(x[1])
            o.pose.pose.orientation = Quaternion(z=math.sin(x[2] / 2), w=math.cos(x[2] / 2))
            o.pose.covariance = _cov6(C)
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = map(float, v)
            o.twist.covariance = _cov6(Cv)
            self.pub.publish(o)
            info.update({k: (round(v, 4) if isinstance(v, float) else v) for k, v in out.items()
                         if k in ('n', 'n_in', 'inlier_ratio', 'iters', 'sigma', 'eig_yaw', 'degenerate', 'keyframe',
                                  'dt')})
            info['eig'] = [round(e, 4) for e in out['eig']]
            info['sig_v'] = [round(math.sqrt(Cv[i, i]), 4) for i in range(3)]
            self.pub_info.publish(String(data=json.dumps(info)))

    rclpy.init()
    n = LidarOdometry()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


def _cov6(C3):
    """3x3 (x, y, yaw) -> 6x6 row-major list with z / roll / pitch unobserved."""
    c = [0.0] * 36
    ix = (0, 1, 5)
    for a in range(3):
        for b in range(3):
            c[ix[a] * 6 + ix[b]] = float(C3[a, b])
    c[14] = c[21] = c[28] = 1e6
    return c


# ------------------------------------------------------------------------------------------------ self-test
def _raycast(segs, pose, n=1450, rmax=12.0, noise=0.02, rng=None):
    """synthetic 2D lidar: segments [(x0,y0,x1,y1)], sensor pose (x, y, yaw); returns ranges (inf = no hit)."""
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    d = np.column_stack([np.cos(a + pose[2]), np.sin(a + pose[2])])
    o = np.array(pose[:2])
    best = np.full(n, np.inf)
    for x0, y0, x1, y1 in segs:
        e = np.array([x1 - x0, y1 - y0])
        w = np.array([x0, y0]) - o
        den = d[:, 0] * (-e[1]) - d[:, 1] * (-e[0])
        with np.errstate(divide='ignore', invalid='ignore'):
            tt = (w[0] * (-e[1]) - w[1] * (-e[0])) / den
            ss = (d[:, 0] * w[1] - d[:, 1] * w[0]) / den
        hit = (np.abs(den) > 1e-12) & (tt > 0) & (ss >= 0) & (ss <= 1)
        best = np.where(hit & (tt < best), tt, best)
    best[best > rmax] = np.inf
    if rng is not None:
        best = best + rng.normal(0, noise, n)
    return best, -math.pi, 2 * math.pi / n


def selftest():
    rng = np.random.default_rng(1)
    room = [(-6, -4, 8, -4), (8, -4, 8, 5), (8, 5, -6, 5), (-6, 5, -6, -4), (2, 1, 3, 1), (3, 1, 3, 2.2),
            (-3, -2, -2.4, -2), (-2.4, -2, -2.4, -1.4), (5, -1, 5.6, -1.6)]
    corridor = [(-30, -1, 30, -1), (-30, 1.1, 30, 1.1)]
    field = [(6, 7, 6.2, 7), (-5, 9, -4.8, 9)]           # two small posts far away (most beams: no return)
    res, ok = {}, True
    for name, segs in (('room', room), ('corridor', corridor), ('open_field', field)):
        core = LidarOdomCore(laser_xyyaw=[0.0, 0.0, 0.0])
        gt = np.array([0.0, 0.0, 0.0])
        v = np.array([0.35, 0.05, 0.25 if name == 'room' else 0.0])
        dt = 1 / 5.5
        errs, ms, sigs, nout = [], [], [], 0
        est = np.zeros(3)
        for k in range(90):
            if k:
                R = _rot(gt[2])
                gt = gt + np.array([*(R @ v[:2] * dt), v[2] * dt])
            rr, a0, ai = _raycast(segs, gt, rng=rng)
            pred = tuple(v * dt * 1.15)                  # odometry prediction with 15 % slip error
            out = core.process(k * dt, rr, a0, ai, 0.0, None, pred if k else None)
            if out['ok']:
                nout += 1
                est = est + np.array([*(_rot(est[2]) @ out['twist'][:2] * dt), out['twist'][2] * dt])
                ms.append(out['ms'])
                sigs.append(np.sqrt(np.diag(out['twist_cov'])))
        err = math.hypot(*(est[:2] - gt[:2]))
        dist = 89 * dt * math.hypot(*v[:2])
        res[name] = dict(published=nout, scans=90, end_err_m=round(err, 3), dist_m=round(dist, 2),
                         yaw_err_deg=round(math.degrees(est[2] - gt[2]), 2),
                         ms_mean=round(float(np.mean(ms)), 2) if ms else None,
                         sig_v_median=[round(float(x), 3) for x in np.median(sigs, axis=0)] if sigs else None,
                         rejected=core.stats['rejected'])
    print(json.dumps(res, indent=1))
    ok &= res['room']['published'] > 80 and res['room']['end_err_m'] < 0.05 * res['room']['dist_m']
    ok &= res['corridor']['sig_v_median'] is not None and res['corridor']['sig_v_median'][0] > 1.0   # along walls
    ok &= res['corridor']['sig_v_median'][1] < 0.3
    ok &= res['open_field']['published'] < 10
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        cv2.setNumThreads(1)
        sys.exit(0 if selftest() else 1)
    main()
