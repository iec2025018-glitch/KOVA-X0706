#!/usr/bin/env python3
"""RGB-D visual odometry for masqiller's D435i (colour + depth), OpenCV + numpy, sized for a Jetson-class CPU.

Per processed frame (max_rate, default 10 Hz; frames in between are skipped, not queued):
  1. colour -> gray, downscaled by `scale` (default 0.5: 320 x 240); depth looked up per feature through the two
     cameras' intrinsics (sim: depth 87 deg and colour 69 deg share one optical frame; on the real robot use the
     realsense aligned depth, depth_topic=/camera/aligned_depth_to_color/image_raw, and its camera_info);
  2. keyframe tracking: features of the current keyframe (Shi-Tomasi corners, one per grid cell, with depth in
     [depth_min, depth_max] and no depth edge in a 3x3 window) are tracked frame to frame with pyramidal KLT
     (forward-backward check). The initial flow comes from the gyro: the rotation since the last frame (imu_topic,
     integrated) predicts every feature with the infinite homography K R K^-1;
  3. pose: PnP + RANSAC (keyframe 3D points -> current 2D, EPnP seed with the IMU/constant-velocity prior), then
     Levenberg-Marquardt refinement on the inliers;
  4. rejection (no output for the frame, counted in /info): too few corners when a keyframe is made (texture-poor
     ground: plain concrete, uniform grass at this resolution, motion blur, darkness), too few tracked points or PnP
     inliers, low inlier ratio, rotation disagreeing with the gyro by more than gyro_gate, implausible speed;
  5. covariance from the inliers: sigma_px^2 (J^T J)^-1 of the reprojection (J from cv2.projectPoints, sigma_px =
     inlier residual RMS, floored), mapped to the base frame through the camera extrinsic, times cov_scale
     (calibrated against ground truth in sim);
  6. new keyframe when tracked inliers < kf_min_inliers, or translation > kf_dist, or rotation > kf_angle.
  7. (camfix 24 Dec) trust gating, so a confident-but-wrong VO (maze: plain floor + plain walls) never reaches the EKF:
     - corners need an ABSOLUTE strength (min eigenvalue >= min_eig_abs over the whole image). goodFeaturesToTrack's
       qualityLevel is relative to the best corner of each grid cell, so in an untextured cell it accepted render
       noise / shadow-map aliasing as "corners" (maze frames: ~1e-5 vs >= 3e-3 for real texture);
     - inlier spread: inliers must cover >= min_spread of the detection grid cells (all on one wall edge = aperture
       problem, translation along the edge unobservable);
     - acceleration gate: the planar twist may not jump by more than acc_max * dt + acc_margin from the last
       accepted one (maze: 57 % of frames jumped > 1.5 m/s^2; the robot cannot);
     - covariance honesty: floors (cov_floor_v, cov_floor_w) and inflation for few inliers / poor spread; a step
       whose planar sigma still exceeds sig_v_max is untrusted.
     An untrusted step is NOT published (ok False, why 'untrusted_<reason>'); tracking state still advances. The EKF
     then runs on wheels + IMU, as designed for VO dropouts.

Output: nav_msgs/Odometry on out_topic (default /visual_odom): pose = integrated base pose in visual_odom_frame
(3D, from the camera chain), twist = planar base velocity (vx, vy, wz) between processed frames + covariance.
The EKF fuses the twist. out_topic/info: String JSON (features, inliers, timing, rejection reason).
"""
import json
import math
import sys
import time
from collections import deque
import os

# one BLAS thread (camfix): idle OpenBLAS workers spinning on a loaded CPU multiplied the process CPU ~4x offline
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')

import cv2
import numpy as np

DEFAULTS = dict(
    max_rate=10.0,                 # Hz of processed frames
    scale=0.5,                     # image downscale for tracking
    max_features=250, grid=(8, 6), quality=0.01, min_distance=8,
    min_corners=40,                # fewer corners at a keyframe = texture-poor (no output)
    depth_min=0.25, depth_max=4.5, depth_edge=0.05,
    klt_win=21, klt_levels=3, fb_max=1.0,
    ransac_px=2.0, ransac_iters=100,
    min_inliers=25, min_inlier_ratio=0.5,
    kf_min_inliers=90, kf_dist=0.25, kf_angle=0.17,
    sigma_px_min=0.5,
    cov_scale=4.0,
    gyro_gate=0.06,                # rad: |VO rotation - gyro rotation| over one step
    max_speed=2.0, max_rate_z=3.0,
    min_eig_abs=1e-3,              # absolute corner strength (cv2.cornerMinEigenVal, block 3, on the scaled gray image)
    min_spread=0.2,                # fraction of grid cells holding inliers
    trust_min_inliers=40,
    acc_max=1.5, acc_margin=0.1,   # m/s^2, m/s: twist jump gate against the last accepted twist (within acc_window)
    acc_window=0.35,
    cov_floor_v=0.01, cov_floor_w=0.01,
    sig_v_max=0.06,                # m/s: planar sigma above this = untrusted
    sync_tol=0.02,                 # s, colour/depth stamp tolerance
)


def rodrigues(R):
    return cv2.Rodrigues(np.asarray(R, float))[0].ravel()


def tf_mat(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.ravel(t)
    return T


def inv_tf(T):
    R, t = T[:3, :3], T[:3, 3]
    return tf_mat(R.T, -R.T @ t)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


class VisualOdomCore:
    """K_c: colour intrinsics (3x3, full resolution), K_d: depth intrinsics, T_bc: camera optical frame in base (4x4)."""

    def __init__(self, K_c, K_d, T_bc, **kw):
        self.P = dict(DEFAULTS)
        self.P.update({k: v for k, v in kw.items() if v is not None})
        P = self.P
        s = P['scale']
        self.K = np.array(K_c, float).copy()
        self.K[:2] *= s
        self.Kinv = np.linalg.inv(self.K)
        self.K_d = np.array(K_d, float)
        self.T_bc = np.asarray(T_bc, float)
        self.T_cb = inv_tf(self.T_bc)
        self.kf = None
        self.prev = None
        self.T_wc = self.T_bc.copy()     # camera pose in the VO world (world = base at start)
        self.T_kc_prev = np.eye(4)       # previous frame pose w.r.t. keyframe (camera)
        self.cov_prev = np.eye(6) * 1e-6
        self.t_prev = None
        self.v_prev = np.zeros(6)
        self.stats = dict(frames=0, published=0, keyframes=0, rejected={})
        self.v_acc = None                # (t, planar twist) of the last accepted step, for the acceleration gate
        self.n_acc_rej = 0
        self.lk = dict(winSize=(P['klt_win'], P['klt_win']), maxLevel=int(P['klt_levels']),
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))

    def _reject(self, why, extra=None):
        self.stats['rejected'][why] = self.stats['rejected'].get(why, 0) + 1
        d = dict(ok=False, why=why)
        if extra:
            d.update(extra)
        return d

    # ------------------------------------------------------------------ depth / features
    def depth_at(self, pts, depth):
        """pts (N,2) in the scaled colour image -> z (N,) from the depth image (nan if invalid / at a depth edge)."""
        s = self.P['scale']
        Kc = self.K.copy()
        Kc[:2] /= s
        x = (pts[:, 0] / s - Kc[0, 2]) / Kc[0, 0]
        y = (pts[:, 1] / s - Kc[1, 2]) / Kc[1, 1]
        ud = np.round(self.K_d[0, 0] * x + self.K_d[0, 2]).astype(int)
        vd = np.round(self.K_d[1, 1] * y + self.K_d[1, 2]).astype(int)
        h, w = depth.shape
        ok = (ud >= 1) & (ud < w - 1) & (vd >= 1) & (vd < h - 1)
        z = np.full(len(pts), np.nan)
        if ok.any():
            uu, vv = ud[ok], vd[ok]
            win = np.stack([depth[vv + dy, uu + dx] for dy in (-1, 0, 1) for dx in (-1, 0, 1)], axis=1)
            zc = depth[vv, uu]
            good = np.isfinite(win).all(1) & (np.nanmax(win, 1) - np.nanmin(win, 1) < self.P['depth_edge'] * zc) \
                & (zc > self.P['depth_min']) & (zc < self.P['depth_max'])
            zz = np.where(good, zc, np.nan)
            z[ok] = zz
        return z

    def detect(self, gray, keep=None):
        """grid-bucketed Shi-Tomasi corners; cells already holding a kept point get none."""
        P = self.P
        h, w = gray.shape
        gx, gy = P['grid']
        per = max(1, int(P['max_features'] // (gx * gy)))
        occ = np.zeros((gy, gx), int)
        if keep is not None and len(keep):
            cx = np.clip((keep[:, 0] * gx / w).astype(int), 0, gx - 1)
            cy = np.clip((keep[:, 1] * gy / h).astype(int), 0, gy - 1)
            np.add.at(occ, (cy, cx), 1)
        out = []
        me = cv2.cornerMinEigenVal(gray, 3) if P.get('min_eig_abs', 0) > 0 else None
        for j in range(gy):
            for i in range(gx):
                need = per - occ[j, i]
                if need <= 0:
                    continue
                x0, x1 = i * w // gx, (i + 1) * w // gx
                y0, y1 = j * h // gy, (j + 1) * h // gy
                c = cv2.goodFeaturesToTrack(gray[y0:y1, x0:x1], need, P['quality'], P['min_distance'])
                if c is not None:
                    c = c.reshape(-1, 2) + [x0, y0]
                    if me is not None:
                        ci = np.clip(np.round(c).astype(int), 0, [w - 1, h - 1])
                        c = c[me[ci[:, 1], ci[:, 0]] >= P['min_eig_abs']]
                    if len(c):
                        out.append(c)
        return np.concatenate(out).astype(np.float32) if out else np.zeros((0, 2), np.float32)

    def make_keyframe(self, gray, depth, T_wc, tracked2d=None, tracked3d_w=None):
        pts = self.detect(gray, tracked2d)
        n_corners = len(pts) + (0 if tracked2d is None else len(tracked2d))
        if tracked2d is not None and len(tracked2d):
            pts = np.concatenate([tracked2d.astype(np.float32), pts])
        z = self.depth_at(pts, depth)
        ok = np.isfinite(z)
        pts, z = pts[ok], z[ok]
        X = np.column_stack([pts, np.ones(len(pts))]) @ self.Kinv.T * z[:, None]
        self.kf = dict(pts=pts, X=X, T_wc=T_wc.copy(), n_corners=n_corners)
        self.prev = dict(gray=gray, pts=pts.copy(), ids=np.arange(len(pts)))
        self.T_kc_prev = np.eye(4)
        self.stats['keyframes'] += 1
        return n_corners, len(pts)

    # ------------------------------------------------------------------ main
    def process(self, t, gray_full, depth, R_gyro_b=None):
        """t: stamp, gray_full: uint8 image (colour camera, full size), depth: float32 metres (depth camera),
        R_gyro_b: rotation of the base from the previous processed frame to this one (3x3, gyro) or None."""
        P = self.P
        t0 = time.perf_counter()
        self.stats['frames'] += 1
        gray = cv2.resize(gray_full, None, fx=P['scale'], fy=P['scale'], interpolation=cv2.INTER_AREA) \
            if P['scale'] != 1.0 else gray_full
        if self.kf is None:
            nc, n3 = self.make_keyframe(gray, depth, self.T_wc)
            self.t_prev = t
            if nc < P['min_corners'] or n3 < P['min_inliers']:
                self.kf = None
                return self._reject('texture_poor', dict(corners=nc, with_depth=n3))
            return dict(ok=False, why='init', corners=nc, with_depth=n3)
        dt = t - self.t_prev
        if dt <= 0:
            return self._reject('time')
        # rotation prior (camera frame): R_c = R_cb R_b R_bc
        R_prior = None
        if R_gyro_b is not None:
            R_prior = self.T_cb[:3, :3] @ R_gyro_b @ self.T_bc[:3, :3]
        p0 = self.prev['pts']
        if len(p0) < P['min_inliers']:
            return self._lost(gray, depth, t, 'few_tracked')
        # KLT with gyro-predicted initial flow: x1 ~ K R^T K^-1 x0 (point moves opposite to the camera rotation)
        if R_prior is not None:
            Hh = self.K @ R_prior.T @ self.Kinv
            q = np.column_stack([p0, np.ones(len(p0))]) @ Hh.T
            p1g = (q[:, :2] / q[:, 2:3]).astype(np.float32)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev['gray'], gray, p0, p1g.copy(),
                                                 flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **self.lk)
        else:
            p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev['gray'], gray, p0, None, **self.lk)
        pb, stb, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev['gray'], p1, p0.copy(),
                                              flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **self.lk)
        fb = np.linalg.norm(pb - p0, axis=1)
        h, w = gray.shape
        good = (st.ravel() == 1) & (stb.ravel() == 1) & (fb < P['fb_max']) & \
            (p1[:, 0] >= 0) & (p1[:, 0] < w) & (p1[:, 1] >= 0) & (p1[:, 1] < h)
        ids = self.prev['ids'][good]
        p1 = p1[good]
        if len(ids) < P['min_inliers']:
            return self._lost(gray, depth, t, 'few_tracked', dict(tracked=int(len(ids))))
        X = self.kf['X'][ids]
        # PnP: keyframe 3D -> current 2D; seed = previous pose * prior step
        T_seed = self.T_kc_prev.copy()
        step = np.eye(4)
        if R_prior is not None:
            step[:3, :3] = R_prior
        step[:3, 3] = self.v_prev[:3] * dt
        T_seed = T_seed @ step                       # keyframe -> current camera (pose of current in kf)
        T_ck_seed = inv_tf(T_seed)
        rv0, tv0 = rodrigues(T_ck_seed[:3, :3]), T_ck_seed[:3, 3].copy()
        try:
            okp, rv, tv, inl = cv2.solvePnPRansac(X, p1, self.K, None, rv0.copy(), tv0.copy(), True,
                                                  int(P['ransac_iters']), P['ransac_px'], 0.99,
                                                  flags=cv2.SOLVEPNP_ITERATIVE)
        except cv2.error:
            okp, inl = False, None
        if not okp or inl is None or len(inl) < P['min_inliers']:
            return self._lost(gray, depth, t, 'pnp_fail', dict(tracked=int(len(ids))))
        inl = inl.ravel()
        ratio = len(inl) / len(ids)
        rv, tv = cv2.solvePnPRefineLM(X[inl], p1[inl], self.K, None, rv, tv)
        proj, J = cv2.projectPoints(X[inl], rv, tv, self.K, None)
        res = (proj.reshape(-1, 2) - p1[inl]).ravel()
        sig = max(P['sigma_px_min'], math.sqrt(float(res @ res) / max(len(res) - 6, 1)))
        Jp = J[:, :6]                                # d(uv)/d(rvec, tvec)
        try:
            C_rt = sig * sig * np.linalg.inv(Jp.T @ Jp)
        except np.linalg.LinAlgError:
            return self._lost(gray, depth, t, 'singular')
        R_ck = cv2.Rodrigues(rv)[0]
        T_ck = tf_mat(R_ck, tv)
        T_kc = inv_tf(T_ck)
        # motion of the camera since the previous processed frame (in the previous camera frame)
        T_step = inv_tf(self.T_kc_prev) @ T_kc
        if R_prior is not None:
            dR = T_step[:3, :3] @ R_prior.T
            ang = np.linalg.norm(rodrigues(dR))
            if ang > P['gyro_gate']:
                return self._lost(gray, depth, t, 'gyro_disagree', dict(dang=round(float(ang), 4)), keep_kf=True)
        # base motion: B = T_bc * C * T_cb
        Bm = self.T_bc @ T_step @ self.T_cb
        dyaw = math.atan2(Bm[1, 0], Bm[0, 0])
        v = np.array([Bm[0, 3], Bm[1, 3], dyaw]) / dt
        if math.hypot(v[0], v[1]) > P['max_speed'] or abs(v[2]) > P['max_rate_z']:
            return self._lost(gray, depth, t, 'too_fast')
        if ratio < P['min_inlier_ratio']:
            return self._lost(gray, depth, t, 'low_inlier_ratio', dict(ratio=round(ratio, 3)), keep_kf=False)
        # covariance: (rvec, tvec) of T_ck -> camera pose perturbation ~ same magnitude; to base via the adjoint
        # (translation first): xi_b = Ad(T_bc) xi_c ; order (v, w)
        C_c = np.zeros((6, 6))
        C_c[:3, :3] = C_rt[3:, 3:]
        C_c[3:, 3:] = C_rt[:3, :3]
        C_c[:3, 3:] = C_rt[3:, :3]
        C_c[3:, :3] = C_rt[:3, 3:]
        Rbc, tbc = self.T_bc[:3, :3], self.T_bc[:3, 3]
        Ad = np.zeros((6, 6))
        Ad[:3, :3] = Rbc
        Ad[:3, 3:] = skew(tbc) @ Rbc
        Ad[3:, 3:] = Rbc
        C_b = Ad @ C_c @ Ad.T
        C_step = (C_b + self.cov_prev) * P['cov_scale']
        sel = [0, 1, 5]
        Cv = C_step[np.ix_(sel, sel)] / (dt * dt)
        self.cov_prev = C_b
        # trust: spread of the inliers over the detection grid, inflation for few inliers / poor spread, floors
        gx, gy = P['grid']
        cells = np.unique(np.clip((p1[inl, 0] * gx / w).astype(int), 0, gx - 1) +
                          gx * np.clip((p1[inl, 1] * gy / h).astype(int), 0, gy - 1))
        spread = len(cells) / float(gx * gy)
        infl = max(1.0, P['trust_min_inliers'] / len(inl)) ** 2 * max(1.0, P['min_spread'] / max(spread, 1e-3)) ** 2
        Cv = Cv * infl + np.diag([P['cov_floor_v'] ** 2, P['cov_floor_v'] ** 2, P['cov_floor_w'] ** 2])
        sig_v = math.sqrt(max(np.linalg.eigvalsh(Cv[:2, :2])))
        untrusted = None
        if len(inl) < P['trust_min_inliers']:
            untrusted = 'untrusted_inliers'
        elif spread < P['min_spread']:
            untrusted = 'untrusted_spread'
        elif sig_v > P['sig_v_max']:
            untrusted = 'untrusted_sigma'
        if untrusted is None and self.v_acc is not None and t - self.v_acc[0] <= P['acc_window'] and self.n_acc_rej < 3:
            jump = math.hypot(v[0] - self.v_acc[1][0], v[1] - self.v_acc[1][1])
            if jump > P['acc_max'] * (t - self.v_acc[0]) + P['acc_margin']:
                untrusted = 'untrusted_accel'
                self.n_acc_rej += 1
        # bookkeeping
        self.T_wc = self.kf['T_wc'] @ T_kc
        self.T_kc_prev = T_kc
        self.v_prev = np.concatenate([T_step[:3, 3] / dt, rodrigues(T_step[:3, :3]) / dt])
        self.t_prev = t
        self.prev = dict(gray=gray, pts=p1[inl], ids=ids[inl])
        kf_ang = np.linalg.norm(rodrigues(T_kc[:3, :3]))
        new_kf = len(inl) < P['kf_min_inliers'] or np.linalg.norm(T_kc[:3, 3]) > P['kf_dist'] or kf_ang > P['kf_angle']
        nc = None
        if new_kf:
            nc, n3 = self.make_keyframe(gray, depth, self.T_wc, tracked2d=p1[inl])
            self.cov_prev = np.zeros((6, 6))     # the next step is measured against this frame itself
        T_wb = self.T_wc @ self.T_cb
        quality = dict(spread=round(spread, 3), sig_v=round(sig_v, 4), infl=round(infl, 2))
        if untrusted:
            d = self._reject(untrusted, dict(twist_untrusted=v, tracked=int(len(ids)), inliers=int(len(inl)),
                                             ratio=ratio, keyframe=bool(new_kf), quality=quality, dt=dt))
            return d
        self.v_acc = (t, v.copy())
        self.n_acc_rej = 0
        self.stats['published'] += 1
        return dict(ok=True, twist=v, twist_cov=Cv, T_wb=T_wb, tracked=int(len(ids)), inliers=int(len(inl)),
                    ratio=ratio, sigma_px=sig, keyframe=bool(new_kf), kf_corners=nc, quality=quality, trusted=True,
                    ms=(time.perf_counter() - t0) * 1e3, dt=dt)

    def _lost(self, gray, depth, t, why, extra=None, keep_kf=False):
        """no output for this frame; restart tracking from a keyframe at the current frame (pose unknown: kept
        from the previous estimate, the gap is bridged by the other EKF inputs)."""
        T_wc = self.T_wc
        nc, n3 = self.make_keyframe(gray, depth, T_wc) if not keep_kf else (None, None)
        if not keep_kf:
            self.cov_prev = np.zeros((6, 6))
        self.t_prev = t
        d = dict(extra or {})
        if nc is not None:
            d.update(corners=nc, with_depth=n3)
            if nc < self.P['min_corners'] or n3 < self.P['min_inliers']:
                self.kf = None
                why = why + '+texture_poor'
        return self._reject(why, d)


# ------------------------------------------------------------------------------------------------ ROS node
def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def decode_image(m):
    """sensor_msgs/Image -> numpy (gray uint8 for colour encodings, float32 metres for depth)."""
    enc = m.encoding.lower()
    buf = np.frombuffer(m.data, np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if enc == 'rgb8' else cv2.COLOR_BGR2GRAY)
    if enc in ('mono8', '8uc1'):
        return buf.reshape(m.height, m.step)[:, :m.width]
    if enc == '32fc1':
        return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
    if enc in ('16uc1', 'mono16'):
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].astype(np.float32) * 1e-3
        d[d == 0] = np.nan
        return d
    raise ValueError(f'unsupported encoding {m.encoding}')


def main():
    import rclpy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from std_msgs.msg import String

    class VisualOdometry(Node):
        def __init__(self):
            super().__init__('visual_odometry')
            p = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
            self.kw = {k: p(k, list(v) if isinstance(v, tuple) else v) for k, v in DEFAULTS.items()}
            self.kw['grid'] = tuple(self.kw['grid'])
            cv2.setNumThreads(int(p('cv_threads', 1)))
            self.frame = p('visual_odom_frame', 'visual_odom')
            self.base = p('base_frame', 'base_footprint')
            self.out = p('out_topic', '/visual_odom')
            self.pub = self.create_publisher(Odometry, self.out, 10)
            self.pub_info = self.create_publisher(String, self.out + '/info', 10)
            self.core = None
            self.K_c = self.K_d = None
            self.depth = deque(maxlen=6)
            self.color = deque(maxlen=6)
            self.gyro = deque(maxlen=600)
            self.t_last_proc = -1e9
            self.t_prev_frame = None
            self.cpu = deque(maxlen=200)
            # pairing-rate check (loc dev2: 93 of 1089 frames processed, images lost in DDS transport, no warning)
            self.rx = dict(color=0, depth=0, proc=0)
            self.rx_win = None
            import tf2_ros
            self.buf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.buf, self)
            self.create_subscription(CameraInfo, p('color_info_topic', '/camera/camera_info'), self.on_ci, 2)
            self.create_subscription(CameraInfo, p('depth_info_topic', '/camera/depth/camera_info'), self.on_di, 2)
            self.create_subscription(Image, p('depth_topic', '/camera/depth/image_raw'), self.on_depth,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, p('color_topic', '/camera/image_raw'), self.on_color,
                                     qos_profile_sensor_data)
            it = p('imu_topic', '/imu/data_fused')
            if it:
                self.create_subscription(Imu, it, self.on_imu, qos_profile_sensor_data)
            self.get_logger().info(f'visual_odometry: imu {it or "none"} -> {self.out}')

        @staticmethod
        def st(m):
            return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

        def on_ci(self, m):
            self.K_c = np.array(m.k).reshape(3, 3)
            self.color_frame = m.header.frame_id

        def on_di(self, m):
            self.K_d = np.array(m.k).reshape(3, 3)

        def on_imu(self, m):
            self.gyro.append((self.st(m), np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])))

        def on_depth(self, m):
            self.depth.append((self.st(m), m))
            self.rx['depth'] += 1
            self.try_pair()

        def gyro_R(self, t0, t1):
            """base rotation from t0 to t1 by integrating the gyro (body rates)."""
            g = [(t, w) for t, w in self.gyro if t0 < t <= t1]
            if len(g) < 2:
                return None
            R = np.eye(3)
            tp = t0
            for t, w in g:
                R = R @ cv2.Rodrigues(w * (t - tp))[0]
                tp = t
            return R

        def init_core(self, frame):
            import rclpy.time
            try:
                tr = self.buf.lookup_transform(self.base, frame, rclpy.time.Time()).transform
            except Exception as e:  # noqa: BLE001
                self.get_logger().info(f'visual_odometry: waiting for TF {self.base} <- {frame} ({e})',
                                       throttle_duration_sec=5.0)
                return
            T_bc = tf_mat(quat_to_R((tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)),
                          [tr.translation.x, tr.translation.y, tr.translation.z])
            self.core = VisualOdomCore(self.K_c, self.K_d, T_bc, **self.kw)
            self.get_logger().info(f'visual_odometry: camera {frame} at {np.round(T_bc[:3, 3], 3).tolist()}')

        def on_color(self, m):
            self.color.append((self.st(m), m))
            self.rx['color'] += 1
            self.check_rx(self.st(m))
            self.try_pair()

        def check_rx(self, t):
            """every 10 s (stamp time): warn when far fewer frames are processed than colour frames arrive (or
            max_rate allows): colour/depth messages lost or never paired."""
            if self.core is None or self.rx_win is None or t < self.rx_win[0]:   # not started yet / clock reset
                self.rx_win = None if self.core is None else (t, dict(self.rx))
                return
            dt = t - self.rx_win[0]
            if dt < 10.0:
                return
            d = {k: self.rx[k] - self.rx_win[1][k] for k in self.rx}
            self.rx_win = (t, dict(self.rx))
            exp = min(self.kw['max_rate'], d['color'] / dt)
            if d['proc'] / dt < 0.5 * exp:
                self.get_logger().warning(
                    f'visual_odometry: {d["proc"] / dt:.1f} frames/s processed, {exp:.1f} expected (colour '
                    f'{d["color"] / dt:.1f}/s, depth {d["depth"] / dt:.1f}/s received over {dt:.0f} s): images lost '
                    'in transport or not paired (large images on best-effort QoS: use a Fast DDS shared-memory '
                    'profile, FASTDDS_DEFAULT_PROFILES_FILE)')

        def try_pair(self):
            """Process a colour frame once a depth within sync_tol has arrived, on whichever of the two arrives
            SECOND. Pairing only on colour arrival never worked in sim: the depth (bridge, depth_noise.py) arrives
            after its colour frame and the previous depth is a whole frame period (33 ms > sync_tol) older, so every
            frame was dropped silently (no /visual_odom, no /visual_odom/info in loc dev1 / ramp1)."""
            if self.K_c is None or self.K_d is None or not self.color:
                return
            if self.core is None:
                self.init_core(self.color[-1][1].header.frame_id)
                if self.core is None:
                    return
            for t, m in reversed(self.color):                   # newest first
                if t - self.t_last_proc < 1.0 / self.core.P['max_rate'] - 1e-3:
                    return                                      # older ones are even closer to the last frame
                best = min(self.depth, key=lambda d: abs(d[0] - t), default=None)
                if best is not None and abs(best[0] - t) <= self.core.P['sync_tol']:
                    while self.color and self.color[0][0] <= t:
                        self.color.popleft()
                    self.process(m, best)
                    return

        def process(self, m, best):
            t = self.st(m)
            c0 = time.thread_time()
            self.t_last_proc = t
            self.rx['proc'] += 1
            gray = decode_image(m)
            depth = decode_image(best[1])
            R = self.gyro_R(self.t_prev_frame, t) if self.t_prev_frame is not None else None
            self.t_prev_frame = t
            out = self.core.process(t, gray, depth, R)
            cpu = (time.thread_time() - c0) * 1e3
            self.cpu.append(cpu)
            info = dict(t=round(t, 3), ok=out['ok'], cpu_ms=round(cpu, 2),
                        cpu_ms_mean=round(sum(self.cpu) / len(self.cpu), 2))
            for k in ('why', 'tracked', 'inliers', 'ratio', 'sigma_px', 'keyframe', 'kf_corners', 'corners',
                      'with_depth', 'dang', 'dt', 'quality'):
                if k in out and out[k] is not None:
                    v = out[k]
                    info[k] = round(float(v), 4) if isinstance(v, (float, np.floating)) else v
            if not out['ok']:
                info['rejected'] = self.core.stats['rejected']
                self.pub_info.publish(String(data=json.dumps(info)))
                return
            v, Cv, T = out['twist'], out['twist_cov'], out['T_wb']
            o = Odometry()
            o.header.stamp = m.header.stamp
            o.header.frame_id = self.frame
            o.child_frame_id = self.base
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, T[:3, 3])
            yaw = math.atan2(T[1, 0], T[0, 0])
            o.pose.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
            pc = [0.0] * 36
            pc[0] = pc[7] = pc[35] = 1e-2
            pc[14] = pc[21] = pc[28] = 1e6
            o.pose.covariance = pc
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = map(float, v)
            c = [0.0] * 36
            ix = (0, 1, 5)
            for a in range(3):
                for b in range(3):
                    c[ix[a] * 6 + ix[b]] = float(Cv[a, b])
            c[14] = c[21] = c[28] = 1e6
            o.twist.covariance = c
            self.pub.publish(o)
            info['sig_v'] = [round(math.sqrt(Cv[i, i]), 4) for i in range(3)]
            self.pub_info.publish(String(data=json.dumps(info)))

    rclpy.init()
    n = VisualOdometry()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


# ------------------------------------------------------------------------------------------------ self-test
def selftest():
    """Synthetic: a textured ground plane seen by the D435i mount (0.5 m high, 30 deg down), robot driving an arc;
    then a uniform (texture-poor) plane that must be rejected."""
    rng = np.random.default_rng(3)
    W, Hh = 640, 480
    fc = W / 2 / math.tan(1.2043 / 2)
    fd = W / 2 / math.tan(1.5184 / 2)
    K_c = np.array([[fc, 0, W / 2], [0, fc, Hh / 2], [0, 0, 1]])
    K_d = np.array([[fd, 0, W / 2], [0, fd, Hh / 2], [0, 0, 1]])
    pitch = math.radians(30)
    R_bl = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    R_lo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])          # optical (z fwd, x right, y down) in link
    T_bc = tf_mat(R_bl @ R_lo, [0.21, 0.0, 0.51])
    tex = (rng.random((2048, 2048)) * 255).astype(np.uint8)
    tex = cv2.GaussianBlur(tex, (0, 0), 2.0)
    tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)
    res_m = 0.004                                                   # 4 mm per texel, 8 m x 8 m

    def render(T_wb, texture):
        T_wc = T_wb @ T_bc
        u, v = np.meshgrid(np.arange(W), np.arange(Hh))
        rays_c = np.stack([(u - W / 2) / fc, (v - Hh / 2) / fc, np.ones_like(u, float)], -1)
        Rw = T_wc[:3, :3]
        o = T_wc[:3, 3]
        d = rays_c @ Rw.T
        lam = -o[2] / np.where(d[..., 2] < -1e-6, d[..., 2], np.nan)
        P = o + d * lam[..., None]
        mx = (P[..., 0] / res_m + 1024).astype(np.float32)
        my = (P[..., 1] / res_m + 1024).astype(np.float32)
        img = cv2.remap(texture, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        # depth image (depth camera intrinsics, same optical frame): z of the ground hit
        rays_d = np.stack([(u - W / 2) / fd, (v - Hh / 2) / fd, np.ones_like(u, float)], -1)
        dd = rays_d @ Rw.T
        lam_d = -o[2] / np.where(dd[..., 2] < -1e-6, dd[..., 2], np.nan)
        z = lam_d.astype(np.float32)                                # z in camera = lambda (ray z component = 1)
        z = z + rng.normal(0, 1, z.shape).astype(np.float32) * 0.00474 * z * z
        return img, z

    res, ok = {}, True
    for name, texture in (('textured', tex), ('uniform', np.full_like(tex, 128))):
        core = VisualOdomCore(K_c, K_d, T_bc)
        x = y = yaw = 0.0
        v, wz, dt = 0.3, 0.2, 0.1
        est = np.zeros(3)
        ms, pub = [], 0
        for k in range(40):
            if k:
                x += v * math.cos(yaw) * dt
                y += v * math.sin(yaw) * dt
                yaw += wz * dt
            T_wb = tf_mat(cv2.Rodrigues(np.array([0, 0, yaw]))[0], [x, y, 0.0])
            img, z = render(T_wb, texture)
            Rg = cv2.Rodrigues(np.array([0, 0, wz * dt]))[0] if k else None
            out = core.process(k * dt, img, z, Rg)
            if out['ok']:
                pub += 1
                ms.append(out['ms'])
                c, s = math.cos(est[2]), math.sin(est[2])
                est += np.array([c * out['twist'][0] - s * out['twist'][1], s * out['twist'][0] + c * out['twist'][1],
                                 out['twist'][2]]) * dt
        res[name] = dict(published=pub, frames=40, end_err_m=round(math.hypot(est[0] - x, est[1] - y), 4),
                         dist_m=round(39 * v * dt, 2), yaw_err_deg=round(math.degrees(est[2] - yaw), 3),
                         ms_mean=round(float(np.mean(ms)), 2) if ms else None, rejected=core.stats['rejected'])
    print(json.dumps(res, indent=1))
    ok &= res['textured']['published'] >= 35 and res['textured']['end_err_m'] < 0.03 * res['textured']['dist_m']
    ok &= res['uniform']['published'] == 0
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        cv2.setNumThreads(1)
        sys.exit(0 if selftest() else 1)
    main()
