#!/usr/bin/env python3
"""Slip-aware wheel odometry for the masqiller swerve rover (opt-in companion of swerve_odometry.py).

swerve_odometry.py fits one rigid-body twist (vx, vy, wz) to the 4 module velocities by plain least squares and
inflates its covariance with the fit residual. On loose ground that is not enough: one wheel spinning in sand pulls
the fit, and when all wheels slip together the fit is self-consistent and reports a confident, wrong speed.
This node keeps the same kinematics and adds, per joint_states message (100 Hz):

  1. per-wheel consistency with the gyro: with the IMU yaw rate wz_g, every module i on its own implies a body
     translation b_i = u_i - wz_g x p_i (u_i = r omega_i [cos th_i, sin th_i], p_i = module position). The 4 b_i must
     agree; an IRLS (Cauchy weights, scale max(tau_abs, tau_rel |v|)) finds the consensus and down-weights (or drops,
     beyond k_reject scales) the wheels that disagree;
  2. wheels flagged by terrain_proprioception (/terrain/wheel_states: SLIPPING / STUCK / BLOCKED / HANGING) are
     down-weighted or dropped before the fit (optional input, read only);
  3. weighted least-squares twist from the remaining wheels (wheel-only wz: the gyro is fused by the EKF itself, so
     it is not folded into the published wz unless fewer than 2 wheels are left);
  4. common-mode slip cues, used for the covariance (they cannot be corrected from the wheels alone):
       - IMU velocity observer: body-frame specific force minus gravity (attitude from a small complementary filter)
         integrated and pulled toward the wheel twist (gain k_obs). Wheels spinning up faster than the body moves
         (slip onset, digging in) show as an innovation |v_wheel - v_obs| above the accelerometer-bias floor;
       - traction demand: |tau_load| / (r Fz) per wheel from /motor_model/state (sim stand-in for the VNH5019 current
         sense), or slope (IMU pitch/roll) + rolling resistance without it. Expected slip = c_slip * demand
         (linear tyre model, see grip_presets.yaml);
       - yaw consistency: |wz_wheels - wz_gyro| (scrub, lateral sliding);
  5. covariance: base sigma^2 * (1 + (rms/rms_ref)^2) + (expected slip * |v|)^2 + observer term + per-dropped-wheel
     term, so the EKF trusts this source less exactly when the wheels are least reliable.

Optional (off by default, ref_gate) exteroceptive slip gate (12 Dec, SLIP_LOCALISATION_12DEC.md): the cues above only
inflate the covariance, and with the wheels as the EKF's only translational velocity source an inflated covariance
still gets integrated (island pad push: 4-9x sigma, 6.6 m of drift in 64 s with the body standing still). With
ref_gate true the node also compares its wheel twist with an independent, confident exteroceptive twist (default
/visual_odom; any nav_msgs/Odometry with a body twist, e.g. /lidar_odom) over the same time interval. A disagreement
d = |v_wheel - v_ref| above max(ref_gate_abs, ref_gate_rel |v_wheel|, ref_gate_k sigma_ref) on ref_gate_n consecutive
reference messages (a single bad frame never trips it) flags slip: until ref_gate_hold_s after the last disagreeing
reference stamp, the translational variance gets (ref_gate_scale d)^2 + ref_gate_var added, i.e. the wheel twist is
effectively excluded and the EKF follows the reference (fault detection and exclusion with a redundant sensor, as
VO-based slip detection on planetary rovers). Without a reference (texture-poor ground, camera dark) nothing changes.
The reference value itself is never folded into the wheel twist, only the decision to distrust the wheels.
Three plausibility checks keep a wrong-but-confident reference (maze: VO on close, plain walls, frame-to-frame
jumps of 0.5 m/s with sigma 0.05) from excluding good wheels (added after the maze gate, 12 Dec): (0) source health:
a frame whose twist changed faster than ref_gate_acc_max since the previous frame is implausible, and a source with
more than ref_gate_health_max implausible frames in the last ref_gate_health_s is not used; (a) ref_gate_wz_tol: the reference's own yaw rate must agree with the
gyro (mean over the same interval) within this tolerance, otherwise that reference is not used at all (no count, no
"fresh" status) - a third, independent sensor decides which of the two disagreeing ones is wrong; (b) ref_gate_faster:
a disagreement only counts when the wheels report MORE speed than the reference (traction slip: spinning against a
step, on loose ground); wheels slower than the reference is not the slip this gate is for.
ref_gate_base_scale (default 3, only with ref_gate): while a reference is fresh, the clean-fit sigma (twist_sigma) is multiplied by
it. The 100 Hz wheel twist is treated by the EKF as white noise of sigma 0.02 m/s per message, but its real errors
(scrub during steer transitions, sub-threshold slip, radius error) are time-correlated, so it out-weighs a 10 Hz VO
that is several times more accurate over distance (island: VO pose 0.016 m end error over 16 m vs wheel+VO 0.27 m).
Scaling it while VO is present lets VO carry the low-frequency motion; without a reference nothing changes.

Optional (off by default) slip learning: with learn_slip true and a reference twist topic (lidar/visual odometry)
the node learns the common-mode slip ratio s_hat = 1 - v_ref/v_wheel (straight driving, both confident) as a linear
function of traction demand and applies v *= (1 - s_hat) when the reference is absent. It is a source of
correlation between inputs of the same EKF, hence opt-in.

Topics in : /joint_states, imu_topic (default /imu/data_fused: 3 x BMI088, bias-corrected), /terrain/wheel_states
            (String JSON, optional), /motor_model/state (String JSON, optional), learn_ref_topic (Odometry, optional)
Topics out: out_topic (default /odom_slip, nav_msgs/Odometry, odom -> base_footprint, no TF),
            attitude_topic (optional, sensor_msgs/Imu): roll/pitch of the internal attitude filter (gyro of the
            fused IMU + gravity from the accelerometer after removing the body acceleration dv/dt + w x v measured
            by the wheels, Mahony-style gyro bias integral) and gyro-integrated yaw,
            out_topic + '/info' (String JSON at info_rate: weights, residuals, flags, slip cues)
The core (class SlipOdomCore) has no ROS dependency; `--selftest` runs it on synthetic slip cases.
"""
import json
import math
import sys

import numpy as np

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]   # (x sign, y sign), same as swerve_driver.py
G = 9.80665

DEFAULTS = dict(
    wheel_radius=0.040, half_wheelbase=0.1403, half_track_home=0.238,
    twist_sigma=[0.02, 0.03, 0.05],       # 1-sigma (vx, vy, wz) for a clean fit, as swerve_odometry.py
    rms_ref=0.01,                         # m/s: fit residual that doubles the variance
    tau_abs=0.03, tau_rel=0.12,           # consistency scale: max(tau_abs, tau_rel * |v|) (m/s)
    k_reject=3.0,                         # a wheel beyond k_reject scales from the consensus is dropped
    state_weight=dict(OK=1.0, SLIPPING=0.15, STUCK=0.0, BLOCKED=0.0, HANGING=0.0),
    state_timeout=0.5,                    # s
    imu_timeout=0.1,                      # s
    gyro_bias_learn=True,                 # learn a residual gyro z bias while all wheels stand still
    still_v=0.004, still_s=0.5, bias_tau_s=4.0,
    att_tau_s=1.5,                        # complementary filter time constant (accel tilt correction)
    att_bias_ki=0.02,                     # 1/s^2: roll/pitch gyro bias integral (Mahony-style)
    att_comp=True,                        # remove the body acceleration (dv/dt + w x v from the wheels) before the tilt
    k_obs=1.5,                            # 1/s, observer pull toward the wheel twist
    innov_floor=0.04,                     # m/s: observer innovation below this is accel bias / vibration
    k_innov=1.0,                          # sigma added per m/s of innovation above the floor
    c_slip=0.30,                          # expected slip = c_slip * traction demand (linear tyre, soft-ish ground)
    crr=0.05,                             # rolling resistance (demand when no motor torque is known)
    wheel_fz=40.0,                        # N per wheel (static): 16.31 kg * 9.81 / 4 (m4 fix 25 Dec; was 36.7 = 14.96 kg)
    motor_timeout=0.5,
    drop_sigma_rel=0.10,                  # extra sigma per dropped wheel, fraction of |v|
    yaw_gate=0.05, yaw_gate_rel=0.15,     # |wz_wheel - wz_gyro| allowed before the yaw variance grows
    max_dt=0.2,
    learn_slip=False, learn_tau_s=8.0, learn_ref_var=0.0025, learn_min_v=0.08,
    ref_gate=False,                       # exteroceptive slip gate (see the docstring); off = old behaviour
    ref_gate_abs=0.03, ref_gate_rel=0.20, ref_gate_k=3.0,   # disagreement threshold: max(abs, rel |v|, k sigma_ref)
    ref_gate_n=2,                         # consecutive disagreeing references before the wheels are distrusted
    ref_gate_hold_s=3.0,                  # s after the last disagreeing reference stamp (covers the VO lag)
    ref_gate_scale=10.0, ref_gate_var=0.25,   # added variance (scale d)^2 + var  (m/s)^2
    ref_gate_sigma_max=0.05,              # m/s: a reference less certain than this is ignored
    ref_gate_max_dt=0.5,                  # s: longest reference interval compared (else 0.1 s assumed)
    ref_gate_base_scale=3.0,              # sigma scale of the clean-fit twist while a reference is fresh (see docstring)
    ref_gate_fresh_s=1.0,                 # s: a reference stamp this recent counts as fresh
    ref_gate_wz_tol=0.02,                 # rad/s: |wz_ref - mean gyro| above this -> reference ignored (<= 0: off)
    ref_gate_faster=True,                 # count a disagreement only when |v_wheel| > |v_ref|
    ref_gate_acc_max=1.5,                 # m/s^2: reference twist change faster than this = implausible frame (<= 0: off)
    ref_gate_health_s=3.0, ref_gate_health_max=0.1,   # window and max implausible fraction of a usable source
    ref_gate_health_min=10,               # frames in the window before a source is used at all (start-up)
)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SlipOdomCore:
    def __init__(self, **kw):
        self.P = dict(DEFAULTS)
        self.P.update({k: v for k, v in kw.items() if v is not None})
        P = self.P
        self.sig2 = np.square(np.asarray(P['twist_sigma'], float))
        self.t_last = None
        self.x = self.y = self.yaw = 0.0
        self.var_xy = self.var_yaw = 0.0
        # IMU
        self.gz = None
        self.t_imu = -1e9
        self.acc = None
        self.roll = self.pitch = 0.0
        self.att_init = False
        self.bias_xy = np.zeros(2)
        self.a_body = np.zeros(3)            # body acceleration from the wheel twist (for the tilt correction)
        self.t_abody = -1e9
        self.bias_z = 0.0
        self.still_t = 0.0
        # observer
        self.v_obs = np.zeros(2)
        self.innov = 0.0
        self.v_prev = np.zeros(2)
        # optional inputs
        self.states = None
        self.t_states = -1e9
        self.demand_motor = None
        self.t_motor = -1e9
        # slip learning (s = a0 + a1 * demand) by recursive least squares
        self.ref = None
        self.t_ref = -1e9
        self.th = np.zeros(2)
        self.Pth = np.eye(2) * 0.05
        self.n_learn = 0
        # exteroceptive slip gate
        self.hist = []                       # (t, vx, vy) of the wheel twist, last ~2 s
        self.ghist = []                      # (t, gz) of the gyro, last ~2 s (ref_gate wz check)
        self.gate_rejects = 0                # references ignored by the plausibility checks (wz, health)
        self.ref_health = {}                 # src -> [(t, implausible)] over ref_gate_health_s
        self.ref_last = {}                   # src -> (t, vx, vy) of its previous message
        self.gate_prev = {}                  # per reference source: last stamp
        self.gate_cnt = {}                   # per source: consecutive disagreements
        self.gate_until = -1e9
        self.gate_d = 0.0
        self.gate_events = 0
        self.gate_last = None                # (t, d, thr, src) of the last comparison
        self.t_ref_ok = -1e9                 # stamp of the last usable reference

    # ------------------------------------------------------------------ inputs
    def on_imu(self, t, gyro, acc):
        P = self.P
        if self.gz is not None and acc is not None and self.att_init:
            dt = min(max(t - self.t_imu, 0.0), 0.05)
            # roll/pitch: gyro integration (Euler-rate kinematics) + accel tilt correction (complementary)
            p, q, r = gyro[0] - self.bias_xy[0], gyro[1] - self.bias_xy[1], gyro[2]
            cr, sr = math.cos(self.roll), math.sin(self.roll)
            tp = math.tan(self.pitch)
            self.roll += dt * (p + (q * sr + r * cr) * tp)
            self.pitch += dt * (q * cr - r * sr)
            ax, ay, az = acc
            if P['att_comp'] and t - self.t_abody < 0.1:
                # specific force = a_body - g_body: remove the motion part so only gravity is left
                ax, ay, az = ax - self.a_body[0], ay - self.a_body[1], az - self.a_body[2]
            nrm = math.sqrt(ax * ax + ay * ay + az * az)
            if abs(nrm - G) < 0.15 * G:       # skip the correction during shocks / strong manoeuvres
                k = dt / P['att_tau_s']
                er = _wrap(math.atan2(ay, az) - self.roll)
                ep = _wrap(math.atan2(-ax, math.hypot(ay, az)) - self.pitch)
                self.roll += k * er
                self.pitch += k * ep
                # gyro bias (body x, y) from the persistent gravity error (small-angle mapping)
                self.bias_xy -= P['att_bias_ki'] * dt * np.array([er, ep])
        elif acc is not None and not self.att_init:
            ax, ay, az = acc
            self.roll, self.pitch = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
            self.att_init = True
        self.gz = float(gyro[2])
        if P['ref_gate']:
            self.ghist.append((t, self.gz))
            if len(self.ghist) > 1 and self.ghist[0][0] < t - 2.0:
                self.ghist = [h for h in self.ghist if h[0] >= t - 2.0]
        self.acc = None if acc is None else np.asarray(acc, float)
        self.t_imu = t

    def on_states(self, t, states):
        self.states, self.t_states = list(states), t

    def on_motor(self, t, tau_load):
        P = self.P
        self.demand_motor = [abs(x) / (P['wheel_radius'] * P['wheel_fz']) for x in tau_load]
        self.t_motor = t

    def on_ref(self, t, vx, vy, var):
        self.ref, self.t_ref = (vx, vy, var), t

    def on_gate_ref(self, t, vx, vy, var, src='ref', wz=None):
        """exteroceptive twist (body frame, mean over (t_prev, t]) for the slip gate; var = max(var_vx, var_vy);
        wz = the reference's yaw rate (None: no plausibility check). Returns the comparison (dict) or None."""
        P = self.P
        t_prev = self.gate_prev.get(src)
        self.gate_prev[src] = t
        if not P['ref_gate']:
            return None
        # source health: frame-to-frame change of the reference twist faster than the robot can accelerate
        # (ref_gate_acc_max) marks the frame implausible; a source with more than ref_gate_health_max of its
        # frames in the last ref_gate_health_s implausible is not used (maze: VO on plain close walls)
        h = self.ref_health.setdefault(src, [])
        last = self.ref_last.get(src)
        self.ref_last[src] = (t, vx, vy)
        if last is not None and 0.0 < t - last[0] <= P['ref_gate_max_dt']:
            h.append((t, math.hypot(vx - last[1], vy - last[2]) / (t - last[0]) > P['ref_gate_acc_max']))
        while h and h[0][0] < t - P['ref_gate_health_s']:
            h.pop(0)
        bad = bool(h) and h[-1][0] == t and h[-1][1]
        if P['ref_gate_acc_max'] > 0.0 and (bad or len(h) < P['ref_gate_health_min']
                                            or sum(b for _, b in h) > P['ref_gate_health_max'] * len(h)):
            self.gate_cnt[src] = 0
            self.gate_rejects += 1
            return dict(d=None, thr=None, active=self.gate_until > t, rejected='health')
        if not (0.0 <= var <= P['ref_gate_sigma_max'] ** 2):
            return None
        dt = t - t_prev if t_prev is not None and 0.0 < t - t_prev <= P['ref_gate_max_dt'] else 0.1
        w = [(vx_, vy_) for (tt, vx_, vy_) in self.hist if t - dt < tt <= t]
        if len(w) < 2:
            return None
        if P['ref_gate_wz_tol'] > 0.0 and wz is not None and math.isfinite(wz):
            g = [gz for (tt, gz) in self.ghist if t - dt < tt <= t]
            if g and abs(wz - float(np.mean(g)) + self.bias_z) > P['ref_gate_wz_tol']:
                self.gate_cnt[src] = 0
                self.gate_rejects += 1
                return dict(d=None, thr=None, active=self.gate_until > t, rejected='wz')
        self.t_ref_ok = max(self.t_ref_ok, t)
        wv = np.mean(np.array(w), axis=0)
        d = float(math.hypot(wv[0] - vx, wv[1] - vy))
        thr = max(P['ref_gate_abs'], P['ref_gate_rel'] * float(np.hypot(*wv)), P['ref_gate_k'] * math.sqrt(var))
        faster = (not P['ref_gate_faster']) or float(np.hypot(*wv)) > math.hypot(vx, vy)
        if d > thr and faster:
            self.gate_cnt[src] = self.gate_cnt.get(src, 0) + 1
            if self.gate_cnt[src] >= P['ref_gate_n']:
                if t >= self.gate_until:
                    self.gate_events += 1
                    self.gate_d = 0.0
                self.gate_until = max(self.gate_until, t + P['ref_gate_hold_s'])
                self.gate_d = max(self.gate_d, d)
        else:
            self.gate_cnt[src] = 0
        self.gate_last = (t, d, thr, src)
        return dict(d=d, thr=thr, active=self.gate_until > t)

    # ------------------------------------------------------------------ main step
    def step(self, t, omega, steer, xy):
        """omega: 4 wheel speeds (rad/s), steer: 4 steering angles (rad), xy: 4 module positions (x, y) in base."""
        P = self.P
        if self.t_last is None or t <= self.t_last:
            self.t_last = t
            return None
        dt = min(t - self.t_last, P['max_dt'])
        self.t_last = t
        r = P['wheel_radius']
        xy = np.asarray(xy, float)
        u = np.array([[r * w * math.cos(th), r * w * math.sin(th)] for w, th in zip(omega, steer)])
        imu_ok = self.gz is not None and t - self.t_imu < P['imu_timeout']
        moving = np.abs(np.asarray(omega)) * r > P['still_v']

        # residual gyro bias while every wheel stands still (imu_fusion already removes most of it)
        if imu_ok and P['gyro_bias_learn'] and not moving.any():
            self.still_t += dt
            if self.still_t > P['still_s'] and abs(self.gz) < 0.05:
                self.bias_z += (dt / P['bias_tau_s']) * (self.gz - self.bias_z)
        else:
            self.still_t = 0.0
        gz = self.gz - self.bias_z if imu_ok else None

        # prior weights from terrain_proprioception
        w0 = np.ones(4)
        st = None
        if self.states is not None and t - self.t_states < P['state_timeout']:
            st = self.states
            w0 = np.array([P['state_weight'].get(s, 1.0) for s in st])

        # unweighted rigid fit (what swerve_odometry.py publishes), for reference / fallback
        A = np.zeros((8, 3))
        A[0::2, 0] = 1.0
        A[1::2, 1] = 1.0
        A[0::2, 2] = -xy[:, 1]
        A[1::2, 2] = xy[:, 0]
        bvec = u.reshape(-1)
        raw, *_ = np.linalg.lstsq(A, bvec, rcond=None)
        wz_ref = gz if gz is not None else raw[2]

        # 1. per-wheel implied body translation and IRLS consensus
        b = u + wz_ref * np.column_stack([xy[:, 1], -xy[:, 0]])
        cand = w0 > 0
        c = np.median(b[cand], axis=0) if cand.sum() >= 2 else np.median(b, axis=0)
        w = w0.copy()
        for _ in range(4):
            e = np.linalg.norm(b - c, axis=1)
            tau = max(P['tau_abs'], P['tau_rel'] * float(np.linalg.norm(c)))
            w = w0 / (1.0 + (e / tau) ** 2)
            w[e > P['k_reject'] * tau] = 0.0
            if w.sum() < 1e-6:
                w = w0.copy()
                break
            c = (w[:, None] * b).sum(axis=0) / w.sum()
        e = np.linalg.norm(b - c, axis=1)
        n_in = int((w > 0.3).sum())
        dropped = 4 - n_in

        # 2. weighted rigid fit from the wheels that are left
        if n_in >= 2:
            W = np.repeat(w, 2)
            sw = np.sqrt(W)
            sol, *_ = np.linalg.lstsq(A * sw[:, None], bvec * sw, rcond=None)
            res = (A @ sol - bvec) * sw
            rms = math.sqrt(float(res @ res) / max(float(W.sum()), 1e-6))
            vx, vy, wz = map(float, sol)
            wz_from_gyro = False
        else:                                   # < 2 wheels trustworthy: translation from the consensus, wz from gyro
            vx, vy = map(float, c)
            wz = float(wz_ref)
            rms = float(np.median(e))
            wz_from_gyro = True
        v = np.array([vx, vy])
        speed = float(np.linalg.norm(v))
        # body acceleration for the attitude filter: d/dt of the wheel twist (low-passed) + w x v (centripetal)
        if n_in >= 3 and dt > 0:
            dv = (v - self.v_prev) / dt
            wzz = gz if gz is not None else wz
            a_new = np.array([dv[0] - wzz * vy, dv[1] + wzz * vx, 0.0])
            self.a_body += min(1.0, dt / 0.08) * (a_new - self.a_body)
            self.t_abody = t

        # 3. slip cues
        # 3a IMU velocity observer (body frame, planar)
        innov = 0.0
        if imu_ok and self.acc is not None and self.att_init:
            sr, cr = math.sin(self.roll), math.cos(self.roll)
            sp, cp = math.sin(self.pitch), math.cos(self.pitch)
            g_b = G * np.array([-sp, sr * cp, cr * cp])
            a_b = self.acc - g_b
            wzz = gz if gz is not None else wz
            dv = np.array([a_b[0] + wzz * self.v_obs[1], a_b[1] - wzz * self.v_obs[0]])
            self.v_obs = self.v_obs + dt * dv + (P['k_obs'] * dt) * (v - self.v_obs)
            if not moving.any() and speed < P['still_v']:
                self.v_obs[:] = 0.0                     # zero-velocity update at rest
            innov = float(np.linalg.norm(v - self.v_obs))
        else:
            self.v_obs = v.copy()
        self.innov += min(1.0, dt / 0.1) * (innov - self.innov)
        # 3b traction demand
        motor_ok = self.demand_motor is not None and t - self.t_motor < P['motor_timeout']
        slope = math.hypot(math.sin(self.pitch), math.sin(self.roll)) if self.att_init else 0.0
        if motor_ok:
            dm = [d for d, ww in zip(self.demand_motor, w) if ww > 0.3] or self.demand_motor
            demand = float(np.mean(dm))
        else:
            demand = (slope + P['crr']) if speed > P['still_v'] else 0.0
        s_exp = P['c_slip'] * demand
        # 3c yaw consistency
        yaw_err = abs(wz - gz) if (gz is not None and not wz_from_gyro) else 0.0
        yaw_tol = P['yaw_gate'] + P['yaw_gate_rel'] * abs(gz if gz is not None else wz)

        # optional slip learning / correction
        s_hat, applied = 0.0, False
        if P['learn_slip']:
            s_hat = float(np.clip(self.th[0] + self.th[1] * demand, 0.0, 0.8))
            ref_ok = self.ref is not None and t - self.t_ref < 0.5 and self.ref[2] < P['learn_ref_var']
            if ref_ok and speed > P['learn_min_v'] and abs(wz) < 0.15 and n_in >= 3:
                s_meas = 1.0 - (self.ref[0] * vx + self.ref[1] * vy) / (speed * speed)
                if -0.3 < s_meas < 0.9:
                    h = np.array([1.0, demand])
                    lam = math.exp(-dt / P['learn_tau_s'])
                    k = self.Pth @ h / (lam + h @ self.Pth @ h)
                    self.th = self.th + k * (s_meas - h @ self.th)
                    self.Pth = (self.Pth - np.outer(k, h @ self.Pth)) / lam
                    self.n_learn += 1
            elif self.n_learn > 50 and s_hat > 0.0:
                vx, vy = vx * (1.0 - s_hat), vy * (1.0 - s_hat)
                applied = True

        # wheel twist history for the exteroceptive gate (before any slip correction)
        if P['ref_gate']:
            self.hist.append((t, vx, vy))
            if len(self.hist) > 1 and self.hist[0][0] < t - 2.0:
                self.hist = [h for h in self.hist if h[0] >= t - 2.0]

        # 4. covariance
        k_rms = 1.0 + (rms / P['rms_ref']) ** 2
        var = self.sig2 * k_rms
        if P['ref_gate'] and P['ref_gate_base_scale'] != 1.0 and t - self.t_ref_ok < P['ref_gate_fresh_s']:
            var = var * P['ref_gate_base_scale'] ** 2
        extra_v = (s_exp * speed) ** 2 + (P['k_innov'] * max(0.0, self.innov - P['innov_floor'])) ** 2 \
            + dropped * (P['drop_sigma_rel'] * speed) ** 2
        if st is not None and any(s in ('STUCK', 'BLOCKED') for s in st):
            extra_v += (0.5 * speed) ** 2           # the body may be standing while wheels turn
        if applied:
            extra_v += (0.5 * s_hat * speed) ** 2
        gate_on = P['ref_gate'] and t < self.gate_until
        if gate_on:
            extra_v += (P['ref_gate_scale'] * self.gate_d) ** 2 + P['ref_gate_var']
        elif P['ref_gate'] and self.gate_d > 0.0:
            self.gate_d = 0.0
        var[0] += extra_v
        var[1] += extra_v
        if wz_from_gyro:
            var[2] = 1e3                            # not a wheel measurement: keep it out of the EKF
        elif yaw_err > yaw_tol:
            var[2] += (yaw_err - yaw_tol) ** 2 * 4.0

        # pose integration (midpoint) and its growing covariance, as swerve_odometry.py
        ym = self.yaw + 0.5 * wz * dt
        cy, sy = math.cos(ym), math.sin(ym)
        self.x += (cy * vx - sy * vy) * dt
        self.y += (sy * vx + cy * vy) * dt
        self.yaw = _wrap(self.yaw + wz * dt)
        self.var_xy += (var[0] + var[1]) * 0.5 * dt * dt + 1e-6 * speed * dt
        self.var_yaw += min(var[2], 1.0) * dt * dt + 1e-5 * abs(wz) * dt
        self.v_prev = np.array([vx, vy])
        return dict(t=t, vx=vx, vy=vy, wz=wz, var=[float(x) for x in var], x=self.x, y=self.y, yaw=self.yaw,
                    var_xy=self.var_xy, var_yaw=self.var_yaw, raw=[float(x) for x in raw],
                    weights=[round(float(x), 3) for x in w], resid=[round(float(x), 4) for x in e],
                    n_in=n_in, rms=rms, innov=self.innov, demand=demand, s_exp=s_exp, slope=slope,
                    yaw_err=yaw_err, gz=gz, bias_z=self.bias_z, states=st, s_hat=s_hat, s_applied=applied,
                    wz_from_gyro=wz_from_gyro, roll=self.roll, pitch=self.pitch, gate=bool(gate_on),
                    gate_d=self.gate_d, gate_events=self.gate_events, gate_rejects=self.gate_rejects,
                    gate_cmp=None if self.gate_last is None else [round(v, 4) if isinstance(v, float) else v
                                                                  for v in self.gate_last])


# ------------------------------------------------------------------------------------------------ ROS node
def main():
    import rclpy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import String

    class SlipOdometry(Node):
        def __init__(self):
            super().__init__('slip_odometry')
            p = lambda k, v: self.declare_parameter(k, v).value  # noqa: E731
            kw = {k: p(k, v) for k, v in DEFAULTS.items() if not isinstance(v, dict)}
            sw = dict(DEFAULTS['state_weight'])
            for k in list(sw):
                sw[k] = p('state_weight_' + k.lower(), sw[k])
            kw['state_weight'] = sw
            self.core = SlipOdomCore(**kw)
            self.hx, self.hy0 = kw['half_wheelbase'], kw['half_track_home']
            self.odom_frame = p('odom_frame', 'odom')
            self.base_frame = p('base_frame', 'base_footprint')
            self.out = p('out_topic', '/odom_slip')
            self.info_rate = p('info_rate', 5.0)
            self.wheels = [n + '_wheel_joint' for n in NAMES]
            self.steers = [n + '_steer_joint' for n in NAMES]
            self.pub = self.create_publisher(Odometry, self.out, 20)
            self.pub_info = self.create_publisher(String, self.out + '/info', 5)
            # optional: roll/pitch (+ gyro-integrated yaw) as sensor_msgs/Imu, e.g. for the elevation mapper
            self.att_topic = p('attitude_topic', '')
            self.pub_att = self.create_publisher(Imu, self.att_topic, 20) if self.att_topic else None
            self.yaw_att = 0.0
            self.t_att = None
            self.last_info = -1e9
            self.create_subscription(JointState, p('joint_states_topic', '/joint_states'), self.on_js, 50)
            imu_topic = p('imu_topic', '/imu/data_fused')
            if imu_topic:
                self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
            st = p('wheel_states_topic', '/terrain/wheel_states')
            if st:
                self.create_subscription(String, st, self.on_states, 10)
            mt = p('motor_state_topic', '/motor_model/state')
            if mt:
                self.create_subscription(String, mt, self.on_motor, 10)
            rt = p('learn_ref_topic', '')
            if rt and kw['learn_slip']:
                self.create_subscription(Odometry, rt, self.on_ref, 10)
            gts = list(p('ref_gate_topics', ['/visual_odom']) or [])
            if kw['ref_gate']:
                for gt_ in [g for g in gts if g]:
                    self.create_subscription(Odometry, gt_, lambda m, s=gt_: self.on_gate(m, s), 10)
                self.get_logger().info(f'slip_odometry: exteroceptive slip gate on {gts}')
            self.get_logger().info(f'slip_odometry: imu {imu_topic or "none"}, states {st or "none"}, '
                                   f'motor {mt or "none"} -> {self.out}')

        @staticmethod
        def stamp(m):
            return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

        def on_imu(self, m):
            acc = None if m.linear_acceleration_covariance[0] < 0 else \
                (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
            t = self.stamp(m)
            self.core.on_imu(t, (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z), acc)
            if self.pub_att is not None and self.core.att_init:
                if self.t_att is not None:
                    self.yaw_att += (m.angular_velocity.z - self.core.bias_z) * min(max(t - self.t_att, 0.0), 0.05)
                self.t_att = t
                r, pt, y = self.core.roll, self.core.pitch, self.yaw_att
                cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(pt / 2), math.sin(pt / 2),
                                          math.cos(y / 2), math.sin(y / 2))
                o = Imu()
                o.header = m.header
                o.orientation.x = sr * cp * cy - cr * sp * sy
                o.orientation.y = cr * sp * cy + sr * cp * sy
                o.orientation.z = cr * cp * sy - sr * sp * cy
                o.orientation.w = cr * cp * cy + sr * sp * sy
                sa = math.radians(0.2) ** 2
                o.orientation_covariance = [sa, 0.0, 0.0, 0.0, sa, 0.0, 0.0, 0.0, 1e3]
                o.angular_velocity = m.angular_velocity
                o.angular_velocity_covariance = m.angular_velocity_covariance
                o.linear_acceleration = m.linear_acceleration
                o.linear_acceleration_covariance = m.linear_acceleration_covariance
                self.pub_att.publish(o)

        def on_states(self, m):
            try:
                d = json.loads(m.data)
                self.core.on_states(self.stamp_now(), [w['state'] for w in d['wheels']][:4])
            except (ValueError, KeyError, TypeError):
                pass

        def on_motor(self, m):
            try:
                d = json.loads(m.data)
                if d.get('enabled', True) and 'tau_load' in d:
                    self.core.on_motor(self.stamp_now(), d['tau_load'][:4])
            except (ValueError, KeyError, TypeError):
                pass

        def on_gate(self, m, src):
            c = m.twist.covariance
            wz = m.twist.twist.angular.z if 0.0 < c[35] < 1e3 else None     # yaw rate given -> plausibility check
            self.core.on_gate_ref(self.stamp(m), m.twist.twist.linear.x, m.twist.twist.linear.y, max(c[0], c[7]), src,
                                  wz=wz)

        def on_ref(self, m):
            self.core.on_ref(self.stamp(m), m.twist.twist.linear.x, m.twist.twist.linear.y,
                             max(m.twist.covariance[0], m.twist.covariance[7]))

        def stamp_now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_js(self, m):
            idx = {n: i for i, n in enumerate(m.name)}
            if not all(n in idx for n in self.wheels + self.steers) or len(m.velocity) < len(m.name):
                return
            wl = m.position[idx['width_left_joint']] if 'width_left_joint' in idx else 0.0
            wr = m.position[idx['width_right_joint']] if 'width_right_joint' in idx else wl
            xy = [(sx * self.hx, sy * (self.hy0 + (wl if sy > 0 else wr))) for sx, sy in SIGNS]
            om = [m.velocity[idx[n]] for n in self.wheels]
            th = [m.position[idx[n]] for n in self.steers]
            out = self.core.step(self.stamp(m), om, th, xy)
            if out is None:
                return
            o = Odometry()
            o.header.stamp = m.header.stamp
            o.header.frame_id = self.odom_frame
            o.child_frame_id = self.base_frame
            o.pose.pose.position.x, o.pose.pose.position.y = out['x'], out['y']
            o.pose.pose.orientation = Quaternion(z=math.sin(out['yaw'] / 2), w=math.cos(out['yaw'] / 2))
            pc = [0.0] * 36
            pc[0] = pc[7] = out['var_xy']
            pc[14] = pc[21] = pc[28] = 1e6
            pc[35] = out['var_yaw']
            o.pose.covariance = pc
            o.twist.twist.linear.x, o.twist.twist.linear.y = out['vx'], out['vy']
            o.twist.twist.angular.z = out['wz']
            tc = [0.0] * 36
            tc[0], tc[7], tc[35] = out['var']
            tc[14] = tc[21] = tc[28] = 1e6
            o.twist.covariance = tc
            self.pub.publish(o)
            if out['t'] - self.last_info >= 1.0 / self.info_rate:
                self.last_info = out['t']
                d = {k: (round(v, 5) if isinstance(v, float) else v) for k, v in out.items()
                     if k not in ('x', 'y', 'yaw', 'var_xy', 'var_yaw')}
                d['var'] = [round(v, 6) for v in out['var']]
                d['raw'] = [round(v, 4) for v in out['raw']]
                self.pub_info.publish(String(data=json.dumps(d)))

    rclpy.init()
    n = SlipOdometry()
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
    """Synthetic: straight drive at 0.3 m/s + a turn; one wheel spins at 2x; then all four slip 30 % on a slope."""
    rng = np.random.default_rng(0)
    core = SlipOdomCore()
    r = DEFAULTS['wheel_radius']
    xy = [(sx * 0.1403, sy * 0.238) for sx, sy in SIGNS]
    t, ok = 0.0, True
    res = {}

    def wheel_cmd(vx, vy, wz, slip=(0, 0, 0, 0), spin=None):
        om, th = [], []
        for i, (x, y) in enumerate(xy):
            ux, uy = vx - wz * y, vy + wz * x
            sp = math.hypot(ux, uy)
            th.append(math.atan2(uy, ux) if sp > 1e-6 else 0.0)
            f = 1.0 / (1.0 - slip[i])
            om.append(sp * f / r * (spin if spin is not None and i == 0 else 1.0) + rng.normal(0, 0.02))
        return om, th

    def run(name, secs, vx, vy, wz, **kw):
        nonlocal t
        errs, vars_ = [], []
        for _ in range(int(secs * 100)):
            t += 0.01
            pitch = kw.get('pitch', 0.0)
            acc = (-G * math.sin(pitch), 0.0, G * math.cos(pitch))     # specific force at constant speed
            core.on_imu(t, (0.0, 0.0, wz + rng.normal(0, 0.003)), (acc[0] + rng.normal(0, 0.02), rng.normal(0, 0.02),
                                                                    acc[2] + rng.normal(0, 0.02)))
            om, th = wheel_cmd(vx, vy, wz, **{k: v for k, v in kw.items() if k in ('slip', 'spin')})
            o = core.step(t, om, th, xy)
            if o is not None:
                errs.append(math.hypot(o['vx'] - vx, o['vy'] - vy))
                vars_.append(o['var'][0])
        res[name] = dict(err_ms=round(float(np.mean(errs[-100:])), 4), sigma_ms=round(math.sqrt(np.mean(vars_[-100:])), 4),
                         raw_err=round(math.hypot(o['raw'][0] - vx, o['raw'][1] - vy), 4), weights=o['weights'])
        return res[name]

    run('still', 1.0, 0, 0, 0)
    a = run('clean', 3.0, 0.3, 0.0, 0.0)
    b = run('turn', 3.0, 0.25, 0.0, 0.4)
    c = run('one_wheel_spins_2x', 3.0, 0.3, 0.0, 0.0, spin=2.0)
    # 12 deg slope: the accelerometer x reads +g sin(pitch) when nose up (body pitched up = negative pitch in REP-103)
    d = run('all_slip_30pc_slope', 3.0, 0.3, 0.0, 0.0, slip=(0.3, 0.3, 0.3, 0.3), pitch=-math.radians(12))
    print(json.dumps(res, indent=1))
    ok &= a['err_ms'] < 0.01 and a['sigma_ms'] < 0.03
    ok &= b['err_ms'] < 0.02
    ok &= c['err_ms'] < 0.02 and c['raw_err'] > 0.05 and c['weights'][0] < 0.1
    ok &= d['sigma_ms'] > 0.5 * d['err_ms']            # honest: sigma covers most of the (uncorrectable) slip error
    # exteroceptive gate (ref_gate): a reference twist at 10 Hz; wheels agree -> no change; wheels spin while the
    # reference says the body stands -> the translational sigma goes beyond 0.5 m/s within the persistence time
    gcore = SlipOdomCore(ref_gate=True)
    tg = 0.0
    sig = {}
    # gate_vo_bad: the reference says stop but its yaw rate (0.2 rad/s) contradicts the gyro (0) -> ignored, no gate;
    # gate_ref_faster: the reference reports more speed than the wheels -> not traction slip, no gate
    for name, v_wheel, v_ref, wz_ref, secs in (('gate_agree', 0.3, 0.3, 0.0, 3.0), ('gate_stall', 0.3, 0.0, 0.0, 3.0),
                                               ('gate_release', 0.3, 0.3, 0.0, 5.0),
                                               ('gate_vo_bad', 0.3, 0.0, 0.2, 5.0),
                                               ('gate_ref_faster', 0.1, 0.4, 0.0, 3.0),
                                               ('gate_jitter', 0.3, None, 0.0, 5.0)):
        last = None
        for k in range(int(secs * 100)):
            tg += 0.01
            gcore.on_imu(tg, (0.0, 0.0, rng.normal(0, 0.003)), (rng.normal(0, 0.02), rng.normal(0, 0.02), G))
            om = [v_wheel / r + rng.normal(0, 0.02) for _ in range(4)]
            last = gcore.step(tg, om, [0.0] * 4, xy) or last
            if k % 10 == 9:
                vr = v_ref if v_ref is not None else (0.0 if (k // 10) % 2 else 0.4)     # jitter: 0 / 0.4 m/s
                gcore.on_gate_ref(tg - 0.05, vr, 0.0, 0.008 ** 2, 'vo', wz=wz_ref)
        sig[name] = dict(sigma_ms=round(math.sqrt(last['var'][0]), 4), gate=last['gate'], events=last['gate_events'],
                         rejects=last['gate_rejects'])
    print(json.dumps(sig))
    sb = DEFAULTS['ref_gate_base_scale'] * DEFAULTS['twist_sigma'][0]     # clean sigma while the reference is fresh
    ok &= abs(sig['gate_agree']['sigma_ms'] - sb) < 0.2 * sb and not sig['gate_agree']['gate']
    ok &= sig['gate_stall']['sigma_ms'] > 0.5 and sig['gate_stall']['gate']
    ok &= abs(sig['gate_release']['sigma_ms'] - sb) < 0.2 * sb and not sig['gate_release']['gate'] \
        and sig['gate_release']['events'] == 1
    ok &= not sig['gate_vo_bad']['gate'] and sig['gate_vo_bad']['events'] == 1 and sig['gate_vo_bad']['rejects'] > 40
    ok &= not sig['gate_ref_faster']['gate'] and sig['gate_ref_faster']['events'] == 1
    ok &= not sig['gate_jitter']['gate'] and sig['gate_jitter']['events'] == 1 \
        and sig['gate_jitter']['rejects'] - sig['gate_ref_faster']['rejects'] > 40
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(0 if selftest() else 1)
    main()
