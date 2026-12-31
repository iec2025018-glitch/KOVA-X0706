#!/usr/bin/env python3
"""Triple-IMU fusion for masqiller: three BMI088 units -> one body-frame IMU stream, with cross-checking.

Why three: each unit is mounted rotated differently (A identity, B 90 deg about z, C a cyclic axis permutation),
so every body axis is measured by a different physical chip axis on each unit. Axis-specific bias, scale and
vibration errors are then independent across units and show up as disagreement.

Per sample (driven by unit A's messages; B and C use their latest sample if it is fresh):
  1. rotate each unit's gyro / accel into the body frame (rotation from TF, or the `mount_rpy` parameter);
  2. move each accel to the common reference point: a_ref = a_i - alpha x r_i - w x (w x r_i)
     (r_i = unit's lever arm from the reference point, w / alpha from the fused gyro);
  3. subtract each unit's estimated gyro bias (learned while the robot stands still, see below);
  4. per axis: median of the healthy units; a unit further than `k_sigma` * sigma (+ `abs_gate`) from the median
     on that axis is voted out for that sample; fused value = mean of the units left;
  5. a unit voted out on > `fault_ratio` of the samples in a sliding window is marked FAULTY and left out
     entirely until it agrees again for `recover_s`.
Correction (gyro bias, per unit, body frame; ZARU = zero angular rate update): the robot is stationary when, for
`still_s`, every healthy unit is QUIET and (if `still_twist_topic` is set) the wheel odometry twist is ~0
(|v| < `still_v`, |wz| < `still_wz`). Quiet = gyro and accel std over the window < `still_gyro_std` /
`still_acc_std` (bias-invariant, the classic ZUPT/SHOE-style variance test) and |w - bias| < `still_gyro`, |a| within
`still_acc` of g (before the boot calibration; `still_gyro_cal` after it. Loose gates sized for UNCALIBRATED parts: BMI088 zero-rate offset +-1 deg/s/axis, zero-g offset
+-20 mg typ; the old tight gates 0.05 rad/s / 0.25 m/s^2 were never met by the sim's drawn offsets, so no bias was
ever learnt: +0.004 rad/s yaw drift in the loc dev1 run). While stationary each unit's bias is learnt:
  boot   the first `boot_calib_s` of stationary samples are averaged (cumulative mean: converges in seconds, as the
         turn-on gyro calibration of PX4 / ArduPilot / IMU drivers does while the vehicle is kept still);
  online then an exponential update with time constant `bias_tau_s` at every later stop (tracks thermal drift).
Until the boot calibration is done the output gyro covariance is `uncal_gyro_var` (EKFs lean on the wheels). Earth
rate (0.004 deg/s) is far below the BMI088 offset. Bias learnt from 3 units also flags a unit whose bias drifts far
from the others. Works with 1..3 units (in_topics), e.g. a single /imu/data -> /imu/data_unbiased for the default EKF.

Calibration (opt-in, masqiller_calibration calib_merge.py -> calibration_params.yaml): `gyro_bias`, `acc_bias`
(9 values: unit a xyz, b xyz, c xyz, each in its own chip frame, rad/s and m/s^2) and `acc_scale` (9 values) are
applied to the raw readings before the mounting rotation: g - gyro_bias, (a - acc_bias) / acc_scale. Empty lists
(the default) = no correction. The mounting rotation comes from TF (URDF loaded with calibration:=) or `mount_rpy`.

Output: sensor_msgs/Imu on `out_topic` (no orientation: orientation_covariance[0] = -1; the complementary filter
downstream estimates attitude), covariances = per-axis variance / units used. /imu/consistency (String, JSON,
2 Hz): health, voted-out counts, residual RMS per unit and axis, bias estimates.
The fusion core (class TripleImu) has no ROS dependency; `--selftest` runs it on simulated BMI088 data.
"""
import json
import math
import sys
from collections import deque

import numpy as np

G = 9.80665


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class TripleImu:
    """Fusion core. R[i]: rotation unit->body, r[i]: lever arm (m, body frame) from the reference point."""

    def __init__(self, R, r, rate_hz=200.0, gyro_sigma=None, acc_sigma=None, k_sigma=6.0, gyro_abs_gate=0.02,
                 acc_abs_gate=0.45, fault_window_s=1.0, fault_ratio=0.5, recover_s=2.0, still_gyro=0.1,
                 still_acc=1.0, still_s=0.5, bias_tau_s=5.0, bias_disagree=0.05, still_gyro_std=None,
                 still_acc_std=None, boot_calib_s=3.0, still_gyro_cal=0.01):
        self.n = len(R); self.R = [np.asarray(m, float) for m in R]; self.r = [np.asarray(v, float) for v in r]
        dt = 1.0 / rate_hz; self.dt = dt
        # BMI088 datasheet: gyro 0.014 deg/s/sqrt(Hz), accel ~175 ug/sqrt(Hz); per-sample sigma at the output rate
        bw = rate_hz / 2.0
        self.sg = gyro_sigma if gyro_sigma is not None else math.radians(0.014) * math.sqrt(bw)
        self.sa = acc_sigma if acc_sigma is not None else 175e-6 * G * math.sqrt(bw)
        self.k = k_sigma; self.gg = gyro_abs_gate; self.ag = acc_abs_gate
        self.win = max(int(fault_window_s * rate_hz), 1); self.fr = fault_ratio; self.rec = int(recover_s * rate_hz)
        self.still_g, self.still_a, self.still_n = still_gyro, still_acc, int(still_s * rate_hz)
        self.alpha_b = dt / bias_tau_s; self.bias_dis = bias_disagree
        # variance gates: 3 x the per-sample noise (+ margin) of a still unit
        self.still_gstd = still_gyro_std if still_gyro_std is not None else 3.0 * self.sg + 0.002
        self.still_astd = still_acc_std if still_acc_std is not None else 3.0 * self.sa + 0.02
        self.swin = [deque() for _ in range(self.n)]           # per unit: (gyro, accel) of the last still_s
        self.wsum = [np.zeros(12) for _ in range(self.n)]       # running sums of g, a, g^2, a^2 (O(1) std)
        self.boot_n = int(boot_calib_s * rate_hz); self.n_learn = 0
        self.still_g_cal = still_gyro_cal   # after the boot calibration |w - bias| must be this small (a smooth slow
                                            # turn passes the variance test; the sim has no vibration to reveal it)
        self.bias = [np.zeros(3) for _ in range(self.n)]
        self.abias = [np.zeros(3) for _ in range(self.n)]   # accel offset relative to the others
        self.prev = {}
        self.out_hist = [deque(maxlen=self.win) for _ in range(self.n)]
        self.healthy = [True] * self.n; self.agree_run = [0] * self.n
        self.res2 = [np.zeros(6) for _ in range(self.n)]; self.cnt = 0
        self.voted = [0] * self.n; self.still_run = 0; self.still = False
        self.w_prev = np.zeros(3); self.alpha = np.zeros(3)

    def _vote(self, vals, sig, gate, key):
        """vals: (n,3) body-frame values, None for missing. Returns fused (3,), used mask (n,3)."""
        idx = [i for i in range(self.n) if vals[i] is not None and self.healthy[i]]
        if not idx:
            idx = [i for i in range(self.n) if vals[i] is not None]
        used = np.zeros((self.n, 3), bool); out = np.zeros(3)
        if not idx:
            return None, used
        V = np.array([vals[i] for i in idx])
        for ax in range(3):
            col = V[:, ax]; med = np.median(col)
            ok = np.abs(col - med) <= self.k * sig + gate
            if len(idx) == 2 and not ok.all():
                # two units disagreeing: keep the one closer to the previous fused value (continuity)
                pv = self.prev.get(key)
                if pv is None:
                    ok[:] = True
                else:
                    ok[:] = False; ok[int(np.argmin(np.abs(col - pv[ax])))] = True
            if not ok.any():
                ok[:] = True
            out[ax] = col[ok].mean()
            for j, i in enumerate(idx):
                used[i, ax] = ok[j]
        self.prev[key] = out.copy()
        return out, used

    @property
    def calibrated(self):
        return self.n_learn >= self.boot_n

    def step(self, gyros, accs, ext_still=None):
        """gyros/accs: lists of per-unit raw (3,) arrays in each unit's own frame, None if missing/stale.
        ext_still: None (no wheel information) or bool (wheel odometry says the robot stands still)."""
        gb = [None if g is None else self.R[i] @ np.asarray(g, float) - self.bias[i] for i, g in enumerate(gyros)]
        w, used_g = self._vote(gb, self.sg, self.gg, 'g')
        if w is None:
            return None
        self.alpha = 0.8 * self.alpha + 0.2 * (w - self.w_prev) / self.dt; self.w_prev = w
        ab = []
        for i, a in enumerate(accs):
            if a is None:
                ab.append(None); continue
            ri = self.r[i]
            ab.append(self.R[i] @ np.asarray(a, float) - self.abias[i] - np.cross(self.alpha, ri) - np.cross(w, np.cross(w, ri)))
        a, used_a = self._vote(ab, self.sa, self.ag, 'a')
        # ---- health bookkeeping
        self.cnt += 1
        for i in range(self.n):
            if gb[i] is None:
                continue
            if self.healthy[i]:
                out = (~used_g[i]).any() or (a is not None and ab[i] is not None and (~used_a[i]).any())
            else:   # excluded unit: does it agree with the fused value again?
                out = bool((np.abs(gb[i] - w) > self.k * self.sg + self.gg).any() or (a is not None and ab[i] is not None
                           and (np.abs(ab[i] - a) > self.k * self.sa + self.ag).any()))
            self.voted[i] += int(out); self.out_hist[i].append(int(out))
            e = np.concatenate([gb[i] - w, (ab[i] - a) if (a is not None and ab[i] is not None) else np.zeros(3)])
            self.res2[i] = 0.99 * self.res2[i] + 0.01 * e * e
            if self.healthy[i] and len(self.out_hist[i]) == self.win and sum(self.out_hist[i]) > self.fr * self.win:
                self.healthy[i] = False; self.agree_run[i] = 0
            elif not self.healthy[i]:
                self.agree_run[i] = 0 if out else self.agree_run[i] + 1
                if self.agree_run[i] >= self.rec:
                    self.healthy[i] = True; self.out_hist[i].clear()
        # ---- stationary detection and bias learning (raw readings, healthy units)
        hs = [i for i in range(self.n) if self.healthy[i] and gb[i] is not None and ab[i] is not None]
        nw = max(self.still_n, 2)
        for i in range(self.n):
            if gb[i] is not None and ab[i] is not None:
                x = np.concatenate([gb[i], ab[i]]); x = np.concatenate([x, x * x])
                self.swin[i].append(x); self.wsum[i] += x
                if len(self.swin[i]) > nw:
                    self.wsum[i] -= self.swin[i].popleft()

        def calm(i):     # std of gyro / accel over the window below the variance gates
            if len(self.swin[i]) < nw:
                return False
            m = self.wsum[i] / nw; sd = np.sqrt(np.maximum(m[6:] - m[:6] ** 2, 0.0))
            return sd[:3].max() < self.still_gstd and sd[3:].max() < self.still_astd
        g_gate = self.still_g_cal if self.calibrated else self.still_g
        quiet = bool(hs) and ext_still is not False and all(
            np.linalg.norm(gb[i]) < g_gate and abs(np.linalg.norm(ab[i]) - G) < self.still_a and calm(i)
            for i in hs)
        self.still_run = self.still_run + 1 if quiet else 0
        self.still = self.still_run >= self.still_n
        if self.still:
            self.n_learn += 1
            k = 1.0 / self.n_learn if self.n_learn <= self.boot_n else self.alpha_b   # boot: mean, then EMA
            for i in hs:
                raw = self.R[i] @ np.asarray(gyros[i], float)
                self.bias[i] += k * (raw - self.bias[i])
            if len(hs) >= 2:
                am = np.median(np.array([ab[i] + self.abias[i] for i in hs]), axis=0)
                for i in hs:
                    self.abias[i] += self.alpha_b * (ab[i] + self.abias[i] - am - self.abias[i])
        return w, a, used_g, used_a

    def report(self):
        bm = np.median(np.array(self.bias), axis=0)
        return dict(healthy=self.healthy, still=self.still, calibrated=self.calibrated, still_samples=self.n_learn,
                    voted_out=self.voted, samples=self.cnt,
                    res_rms_gyro_dps=[[round(math.degrees(math.sqrt(v)), 4) for v in r[:3]] for r in self.res2],
                    res_rms_acc_ms2=[[round(math.sqrt(v), 4) for v in r[3:]] for r in self.res2],
                    bias_dps=[[round(math.degrees(v), 4) for v in b] for b in self.bias],
                    bias_outlier=[bool(np.linalg.norm(b - bm) > self.bias_dis) for b in self.bias])


# ------------------------------------------------------------------------------------------------ ROS node
def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    class Fusion(Node):
        def __init__(self):
            super().__init__('imu_fusion')
            p = lambda k, v: self.declare_parameter(k, v).value
            self.topics = p('in_topics', ['/imu/a/data', '/imu/b/data', '/imu/c/data'])
            self.out = p('out_topic', '/imu/data_fused'); self.frame = p('frame_id', 'imu_link')
            self.base = p('base_frame', 'base_footprint'); self.ref = p('reference_frame', 'imu_link')
            rate = p('rate_hz', 200.0); self.stale = p('stale_s', 0.03)
            self.mount_rpy = p('mount_rpy', [0.0, 0.0, 0.0, 0.0, 0.0, 1.5707963, 1.5707963, 0.0, 1.5707963])
            self.lever = p('lever_arms', [0.0] * 9); self.use_tf = p('use_tf', True)
            self.nu = len(self.topics)                       # 1..3 units (1: bias removal for a single IMU)
            # ZARU stationarity from the wheels ('' = IMU-only test): twist topic (nav_msgs/Odometry)
            self.still_twist = p('still_twist_topic', ''); self.still_v = p('still_v', 0.005)
            self.still_wz = p('still_wz', 0.01); self.twist_stale = p('still_twist_stale_s', 0.3)
            self.uncal_var = p('uncal_gyro_var', 1.0e-2); self.wheel = None
            # opt-in calibration of the raw chip readings (empty = off)
            cal = lambda k: [float(v) for v in p(k, rclpy.Parameter.Type.DOUBLE_ARRAY) or []]  # noqa: E731
            gb, ab, asc = cal('gyro_bias'), cal('acc_bias'), cal('acc_scale')
            self.gb = [np.array(gb[3 * i:3 * i + 3]) for i in range(3)] if len(gb) == 9 else None
            self.ab = [np.array(ab[3 * i:3 * i + 3]) for i in range(3)] if len(ab) == 9 else None
            self.asc = [np.array(asc[3 * i:3 * i + 3]) for i in range(3)] if len(asc) == 9 else None
            if self.gb or self.ab or self.asc:
                self.get_logger().info(f'imu_fusion: chip calibration on (gyro_bias {self.gb is not None}, '
                                       f'acc_bias {self.ab is not None}, acc_scale {self.asc is not None})')
            self.kw = dict(rate_hz=rate, k_sigma=p('k_sigma', 6.0), bias_tau_s=p('bias_tau_s', 5.0),
                           still_gyro=p('still_gyro', 0.1), still_acc=p('still_acc', 1.0), still_s=p('still_s', 0.5),
                           recover_s=p('recover_s', 2.0), boot_calib_s=p('boot_calib_s', 3.0),
                           still_gyro_cal=p('still_gyro_cal', 0.01))
            self.core = None; self.last = [None] * self.nu
            self.pub = self.create_publisher(Imu, self.out, 50); self.pub_c = self.create_publisher(String, '/imu/consistency', 5)
            for i, t in enumerate(self.topics):
                self.create_subscription(Imu, t, lambda m, i=i: self.cb(i, m), 50)
            if self.still_twist:
                from nav_msgs.msg import Odometry
                self.create_subscription(Odometry, self.still_twist, self.on_twist, 20)
            if self.use_tf:
                import tf2_ros
                self.buf = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.buf, self)
            self.create_timer(0.5, self.diag)

        def on_twist(self, m):
            v = m.twist.twist
            self.wheel = (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                          math.hypot(v.linear.x, v.linear.y) < self.still_v and abs(v.angular.z) < self.still_wz)

        def _ext_still(self, now):
            if not self.still_twist:
                return None
            if self.wheel is None or abs(now - self.wheel[0]) > self.twist_stale:
                return False            # wheel information configured but missing: do not learn
            return self.wheel[1]

        def _geometry(self):
            """Rotation unit->body and lever arms from TF (frames from the first messages), else parameters."""
            R, r = [], []
            if self.use_tf and all(self.last):
                try:
                    tr = self.buf.lookup_transform(self.base, self.ref, rclpy.time.Time())
                    ref = np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z])
                    for m, _ in self.last:
                        t = self.buf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time()).transform
                        q = t.rotation; x, y, z, w = q.x, q.y, q.z, q.w
                        R.append(np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                                           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]))
                        r.append(np.array([t.translation.x, t.translation.y, t.translation.z]) - ref)
                    self.get_logger().info('imu_fusion: mounting from TF ' + ', '.join(m.header.frame_id for m, _ in self.last))
                    return R, r
                except Exception as e:  # TF not there yet
                    self.get_logger().info(f'imu_fusion: waiting for TF ({e})', throttle_duration_sec=5.0)
                    return None
            if self.use_tf:
                return None
            mr, la = self.mount_rpy, self.lever
            return ([rpy_matrix(*mr[3 * i:3 * i + 3]) for i in range(self.nu)],
                    [np.array(la[3 * i:3 * i + 3]) for i in range(self.nu)])

        def cb(self, i, m):
            now = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            self.last[i] = (m, now)
            # lead = the first unit still sending (A normally; B or C if A dies, else the output would stop)
            if i != next(k for k in range(self.nu) if self.last[k] is not None and now - self.last[k][1] <= self.stale):
                return
            if self.core is None:
                g = self._geometry()
                if g is None:
                    return
                self.core = TripleImu(*g, **self.kw)
            gy, ac = [], []
            for k in range(self.nu):
                if self.last[k] is None or now - self.last[k][1] > self.stale:
                    gy.append(None); ac.append(None); continue
                mk = self.last[k][0]
                g_k = [mk.angular_velocity.x, mk.angular_velocity.y, mk.angular_velocity.z]
                a_k = [mk.linear_acceleration.x, mk.linear_acceleration.y, mk.linear_acceleration.z]
                if self.gb is not None:
                    g_k = list(np.asarray(g_k) - self.gb[k])
                if self.ab is not None:
                    a_k = list(np.asarray(a_k) - self.ab[k])
                if self.asc is not None:
                    a_k = list(np.asarray(a_k) / self.asc[k])
                gy.append(g_k); ac.append(a_k)
            res = self.core.step(gy, ac, self._ext_still(now))
            if res is None:
                return
            w, a, ug, ua = res
            o = Imu(); o.header.stamp = m.header.stamp; o.header.frame_id = self.frame
            o.orientation_covariance[0] = -1.0
            o.angular_velocity.x, o.angular_velocity.y, o.angular_velocity.z = map(float, w)
            ng = np.maximum(ug.sum(axis=0), 1); na = np.maximum(ua.sum(axis=0), 1)
            for ax in range(3):
                o.angular_velocity_covariance[4 * ax] = float(self.core.sg ** 2 / ng[ax]) if self.core.calibrated \
                    else float(self.uncal_var)
                o.linear_acceleration_covariance[4 * ax] = float(self.core.sa ** 2 / na[ax])
            if a is not None:
                o.linear_acceleration.x, o.linear_acceleration.y, o.linear_acceleration.z = map(float, a)
            self.pub.publish(o)

        def diag(self):
            if self.core is not None:
                self.pub_c.publish(String(data=json.dumps(self.core.report())))

    rclpy.init(); n = Fusion()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, Exception):
        pass


# ------------------------------------------------------------------------------------------------ self-test
def selftest(seed=1):
    """Simulated BMI088s at 200 Hz: 60 s rest, 60 s driving (rotation + vibration), faults injected on B and C."""
    rng = np.random.default_rng(seed); fs = 200.0; dt = 1 / fs
    R = [rpy_matrix(0, 0, 0), rpy_matrix(0, 0, math.pi / 2), rpy_matrix(math.pi / 2, 0, math.pi / 2)]
    r = [np.array([0.0, 0.0, 0.0]), np.array([0.03, 0.0, 0.0]), np.array([0.0, 0.03, 0.0])]
    core = TripleImu(R, r, rate_hz=fs)
    sg = math.radians(0.014) * math.sqrt(fs / 2); sa = 175e-6 * G * math.sqrt(fs / 2)
    bias = [np.radians(rng.uniform(-1, 1, 3)) for _ in range(3)]            # BMI088 offset up to +-1 deg/s
    abias = [rng.uniform(-0.2, 0.2, 3) for _ in range(3)]                    # +-20 mg
    T = int(180 * fs); err_f, err_a, err_raw = [], [], []; flags = []
    for k in range(T):
        t = k * dt; drive = 60 <= t < 150
        w_true = np.array([0.3 * math.sin(1.3 * t), 0.2 * math.sin(0.7 * t), 0.5 * math.sin(0.4 * t)]) if drive else np.zeros(3)
        vib = rng.normal(0, 1.5, 3) if drive else np.zeros(3)                # wheel/motor vibration, common mode
        a_true = np.array([0, 0, G]) + vib
        gy, ac = [], []
        for i in range(3):
            g_b = w_true + bias[i] + rng.normal(0, sg, 3)
            a_b = a_true + abias[i] + rng.normal(0, sa, 3) + np.cross(w_true, np.cross(w_true, r[i]))
            if i == 1 and 100 <= t < 110: g_b = g_b + np.array([0.0, 0.0, math.radians(5)])  # B: z gyro step fault
            if i == 2 and 120 <= t < 140 and k % 7 == 0: a_b = a_b + np.array([30.0, 0, 0])  # C: accel spikes (shock)
            gy.append(R[i].T @ g_b); ac.append(R[i].T @ a_b)
        w, a, _, _ = core.step(gy, ac)
        if t >= 60:
            err_f.append(np.linalg.norm(w - w_true)); err_raw.append(np.linalg.norm(R[0] @ gy[0] - bias[0] - w_true))
            err_a.append(np.linalg.norm(a - a_true))
        if 100 <= t < 110: flags.append(not core.healthy[1])
    rep = core.report()
    bias_err = [math.degrees(np.linalg.norm(core.bias[i] - bias[i])) for i in range(3)]
    res = dict(fused_gyro_err_dps_rms=round(math.degrees(float(np.sqrt(np.mean(np.square(err_f))))), 4),
               single_unit_biasfree_gyro_err_dps_rms=round(math.degrees(float(np.sqrt(np.mean(np.square(err_raw))))), 4),
               fused_acc_err_rms=round(float(np.sqrt(np.mean(np.square(err_a)))), 4),
               bias_learn_err_dps=[round(b, 4) for b in bias_err],
               b_fault_flagged_fraction=round(sum(flags) / max(len(flags), 1), 3),
               voted_out=rep['voted_out'], healthy_at_end=rep['healthy'])
    print(json.dumps(res, indent=1))
    ok = (res['fused_gyro_err_dps_rms'] < 0.75 * res['single_unit_biasfree_gyro_err_dps_rms'] and res['fused_acc_err_rms'] < 0.2   # the offset common to all 3 units (+-0.2 m/s2) cannot be voted out
          and max(bias_err) < 0.02
          and res['b_fault_flagged_fraction'] > 0.8 and all(rep['healthy']))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(0 if selftest() else 1)
    main()
