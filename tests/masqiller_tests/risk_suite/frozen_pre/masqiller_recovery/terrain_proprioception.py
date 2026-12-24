#!/usr/bin/env python3
"""Proprioceptive terrain signals and per-wheel slip / stuck detection for masqiller (roadmap B5 + D3).

Per wheel, at `rate` (50 Hz):
  slip      (rim - ground) / max(|rim|, |ground|) along the wheel's rolling direction, in [-1, 1]:
            rim    = wheel omega * r
            ground = (v + wz x p_i + dp_i/dt) . u(steer_i)   (contact-point speed from the body twist; p_i from TF;
                     dp_i/dt = the width arm's sideways speed, so a wheel rolling with its telescoping arm while the
                     body stands still is not 'spinning in place': 11 Dec mix1 false SLIPPING -> STUCK on all four)
            +1 spinning in place, -1 locked and dragged, 0 rolling. Both speeds < slip_v_eps: slip = 0 (undefined).
  spring    suspension joint travel (m, + = compressed, lower limit = full droop) and a full-droop flag
  tof       corner cliff ToF range, the range expected on flat ground from TF, and a "long" (hole) flag
  torque    wheel load torque: /motor_model/state tau_load / tau_avail / i_motor / limited (sim stand-in for the
            real per-wheel current sense: tau = I Kt N eta), else /joint_states effort / effort_limit, else none
  roll, pitch (IMU)
  state     OK | SLIPPING | STUCK | HANGING | BLOCKED, with hysteresis and a minimum duration:
            STUCK    commanded, slip > stuck_slip, body still at that corner, torque high (if known)
            BLOCKED  commanded, wheel (almost) not turning, body still, torque high (if known)  -- kerb, rock
            HANGING  spring at full droop, cliff ToF long, low wheel load (if known per wheel)
            SLIPPING |slip| > slip_on (off below slip_off), not one of the above

Body velocity. /odometry/filtered (EKF: wheel odometry + gyro) is computed FROM the wheels, so when wheels spin
against an obstacle the EKF still reports motion and the slip against it stays small. The node therefore runs a
small velocity observer: the IMU specific force (gravity removed with the IMU attitude) is integrated in the body
frame and pulled toward the EKF twist (gain k_track, with an accelerometer-bias integrator). When the EKF and the
integrated acceleration disagree by more than decouple_gate (the body stopped but the wheels did not), the pull is
released and the observer alone gives the body speed, until they agree again (recouple_gate), the wheel odometry
is self-consistent and unloaded again, the robot is commanded to stop, or decouple_max_s passes. The slip uses the
EKF twist when coupled (as specified) and the observer when decoupled; both values are published.

Topics in : /joint_states, /odometry/filtered, imu_topic (/imu/data; /imu/data_filtered with sensor noise),
            /tof/{fl,fr,bl,br}_cliff (LaserScan), /wheel_controller/commands (requested wheel speeds),
            /motor_model/state (String JSON, optional), TF base_footprint -> wheels / cliff ToFs
Topics out: /terrain/wheel_states (String JSON, per wheel + body), /terrain/stuck (Bool: any wheel STUCK or HANGING,
            `stuck_states`), /terrain/slip (Float64MultiArray FL FR RL RR, for plotting), /diagnostics
"""
import collections
import json
import math

CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')
TOF = ('fl', 'fr', 'bl', 'br')
SIGNS = ((1, 1), (1, -1), (-1, 1), (-1, -1))
STATES = ('OK', 'SLIPPING', 'STUCK', 'HANGING', 'BLOCKED')
PRIORITY = {'HANGING': 4, 'BLOCKED': 3, 'STUCK': 2, 'SLIPPING': 1, 'OK': 0}

DEFAULTS = dict(
    rate=50.0,
    wheel_radius=0.040, half_wheelbase=0.1403, half_track_home=0.238,
    # slip
    slip_v_eps=0.03,          # m/s: below this on both rim and ground the slip is undefined (0)
    slip_tau=0.04,            # s: low-pass on the slip
    slip_on=0.30, slip_off=0.15,
    # body still / commanded
    still_v=0.03,             # m/s: contact point (and body) speed under this = not moving
    still_wz=0.06,            # rad/s
    cmd_min_v=0.03,           # m/s: |requested wheel speed * r| above this = the wheel is being driven
    min_driven=3,             # STUCK / BLOCKED need at least this many driven modules
    steer_moving=0.5,         # rad/s: a module steering faster than this is still aligning ...
    steer_settle=0.3,         # s: ... and STUCK / BLOCKED are not raised until all modules have been settled this
                              # long (a wheel driven while its module still swings fights the others: spin start)
    width_rate_tau=0.06,      # s: low-pass on the width arms' rate (finite difference of width_*_joint positions)
    width_moving=0.008,       # m/s: an arm moving faster than this = the width mechanism is reconfiguring ...
    width_settle=0.4,         # s: ... and STUCK / BLOCKED are not raised until it has been still this long (the
                              # driver's width feed-forward rolls the wheels with the arms: start / stop transients)
    # STUCK / BLOCKED
    stuck_slip=0.60,
    stuck_load=0.25,          # torque ratio (|tau| / tau_max) needed for STUCK when torque is known
    stuck_slip_notorque=0.85, # ... or this slip alone, held t_on STUCK_SLIP (torque lags or is absent)
    blocked_frac=0.25,        # wheel rim speed under this fraction of the requested speed = not turning
    blocked_v=0.012,          # m/s: ... or under this absolute rim speed
    blocked_load=0.45,        # torque ratio needed for BLOCKED when torque is known
    # HANGING
    droop_on=0.003, droop_off=0.006,   # m above the spring's lower limit
    spring_lower=-0.025, spring_upper=0.0095,
    tof_long=0.030,           # m longer than expected on flat ground = hole / drop
    hanging_load=0.25,        # per-wheel torque ratio under this = unloaded (checked only with per-wheel torque)
    hanging_needs_tof=True,
    # timing (min duration in, min duration out)
    t_on=dict(SLIPPING=0.20, STUCK=0.12, STUCK_SLIP=0.25, BLOCKED=0.12, HANGING=0.12),
    t_off=0.30,
    # torque
    torque_source='auto',     # auto (motor model, else joint effort) | motor | effort | none
    effort_limit=1.5,         # N m, wheel joint effort limit (URDF)
    torque_tau=0.06,          # s: low-pass on the torque ratio
    motor_timeout=0.5,
    # observer
    k_track=3.0,              # 1/s pull toward the EKF while coupled
    k_bias=0.3,               # 1/s^2 accelerometer bias integrator (coupled only)
    decouple_gate=0.07,       # m/s
    decouple_hold=0.08,       # s the innovation must stay above the gate
    acc_spike=3.0,            # m/s^2: a sample this far from the median of the last 5 is a contact spike (gz IMU
                              # samples the 1 ms physics without anti-alias filtering) and is replaced by the median
    zupt_gain=10.0,           # 1/s pull to zero while decoupled, wheels stopped and gyro quiet
    zupt_gyro=0.10,           # rad/s
    v_bound_margin=0.05,      # m/s: decoupled |v| <= max(|v_ekf|, |requested|) + margin
    decouple_vmax=0.06,       # m/s: the observer may only decouple to say "stopped" (|v_obs| under this) ...
    observer_confirm=0.0,     # s: ... and its "stopped" is used as the ground reference only after this long
    rock_gyro=0.25,           # rad/s: ... and not while the body rocks (roll/pitch rate: lever-arm and impact terms)
    cmd_steady_s=0.30,        # s: the observer hard-syncs to the EKF while the wheel commands change and this long
                              # after (accelerometer integration under-reads the ramps in Gazebo: impulsive servo
                              # accelerations sampled at 100 Hz, lever-arm pitch terms)
    vref_limit=True,          # rate-limit the wheel-derived reference to the physical body acceleration
    a_body_max=0.8,           # m/s^2 (+ uphill gravity): 4 tau_stall / (r m) = 0.72 for the 330 rpm motor at 15 kg
    impact_acc=1.0,           # m/s^2: raw IMU horizontal accel above this (and a_lim) = real hard stop, follow
    impact_window=0.15,       # s
    a_slide_min=0.05,         # m/s^2: the skid reference decays at least this fast (on a slope) ...
    a_slide_flat=0.3,         # ... and at least this minus the downhill gravity: a flat slide needs mu > 0.03
    skid_window=0.1,          # s: wheel-speed drop measured over this window ...
    skid_margin=0.04,         # m/s: ... must exceed a_lim * window + this (encoder quantization)
    skid_cmd_window=0.25,     # s: ... and the wheel command must have stepped down within this
    skid_cmd_step=3.0,        # a step = one-cycle drop of the mean wheel command > this x a_lim x dt
    skid_max_s=3.0,           # s
    acc_tau=0.05,             # s: low-pass on the IMU accel used for the slide deceleration
    brake_hold=0.5,           # s: the limit stays armed this long after the motors last braked (wheels stop first)
    kmin_ref=True,            # ground reference = EKF twist x min over driven, gripping wheels of rim / predicted
    kmin_apply=0.5,           # ... applied only when that ratio is under this (a wheel really stalling, not motor lag)
    recouple_gate=0.03,       # m/s
    recouple_hold=0.25,       # s
    decouple_max_s=30.0,
    lsq_rms_ok=0.015,         # m/s: wheel odometry self-consistent
    ekf_time_align=False,     # hold the rim speeds (and the gyro yaw rate) d_ekf = EKF receipt - header stamp older,
                              # to match the EKF twist's time of validity. Off: measured net harmful under the timing
                              # model (slip/RESULTS.md, 11 Dec timing section: false SLIPPING on spin ramps with the
                              # 2x delays, +0.01-0.04 s stall latency) and the robot's EKF stamp semantics are unverified
    gravity=9.80665,
    stuck_states=('STUCK', 'HANGING'),
    # wheel current -> torque (torque_source 'current'): tau = (|I| - current_i0) * current_kout, tau_max =
    # motor-model tau_avail if published, else current_stall_torque. Defaults: JGB37-520 330 rpm (1:18.8).
    current_kout=0.0963,      # N m/A at the gearbox output (Kt N eta)
    current_i0=0.08,          # A no-load current
    current_stall_torque=0.108,
    # input degradation (real Teensy 4.1 + VNH5019 + Hall encoders), applied to /joint_states and the motor
    # current before the detector. Off by default (the sim inputs are ideal).
    degrade=False,
    enc_cpr=827.0,            # encoder counts per wheel rev: 11 PPR x 4 edges x 18.8 (107 rpm: x 56 = 2464)
    enc_window=0.020,         # s: speed = counts in the window / window
    link_rate=100.0,          # Hz Teensy -> Jetson packets
    link_latency=[0.002, 0.005],   # s, uniform
    link_drop=0.01,           # packet loss
    cs_v_per_a=0.14,          # VNH5019 current-sense output
    adc_vref=3.3, adc_bits=10.0,   # effective bits
    cs_gain_err=0.10,         # +- per channel (fixed, random)
    cs_noise_a=0.030,         # A RMS
    cs_rc_tau=0.001,          # s
    degrade_seed=1,
)


def clamp(x, a, b):
    return a if x < a else b if x > b else x


def rpy_of(q):
    """(x, y, z, w) -> roll, pitch, yaw."""
    x, y, z, w = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(clamp(2 * (w * y - z * x), -1.0, 1.0))
    yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return r, p, yw


def qrot(q, v):
    """rotate vector v by unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


class Observer:
    """Body-frame velocity from the IMU, pulled toward the EKF twist while the two agree."""

    def __init__(s, P):
        s.P = P
        s.v = [0.0, 0.0, 0.0]
        s.bias = [0.0, 0.0]
        s.coupled = True
        s.t_dec = None
        s.t_agree = None
        s.t = None
        s.ts = None                # sample time of the last integrated IMU sample (None: unknown, receipt times)
        s.innov = 0.0
        s.init = False
        s.hist = []
        s.t_over = None
        s.araw = []                # (t, |horizontal accel|) raw, incl. contact spikes, for the impact test
        s.a_f = [0.0, 0.0]         # spike-filtered horizontal accel (body), low-passed acc_tau
        s.g_b = (0.0, 0.0, -P['gravity'])   # gravity in the body frame (last IMU attitude)

    def a_peak(s, t):
        return max((a for tt, a in s.araw if tt > t - s.P['impact_window']), default=0.0)

    def imu(s, t, q, f, gyro, v_ekf, ctx, ts=None):
        """q orientation (x,y,z,w) body->world, f specific force (body), gyro (body), v_ekf (vx, vy) or None.
        ctx: dict(lsq_rms, any_sat, any_droop, stop_cmd) for the recouple rule. t: receipt time (all the gates and
        holds run on it); ts: sample time (header stamp) or None. The integration step is the sample interval when
        stamps are known (else the receipt interval); a sample older than the previous one is ignored."""
        P = s.P
        stamped = ts is not None and s.ts is not None
        if stamped and ts < s.ts:
            return                       # older than the last integrated sample (out of order): ignore
        if s.t is None or (ts == s.ts if stamped else t <= s.t) or (not s.init and v_ekf is not None):
            # first sample, a repeated time (no interval to integrate over) or not initialised: sync to the EKF
            s.t, s.ts = t, ts
            if v_ekf is not None:
                s.v = [v_ekf[0], v_ekf[1], 0.0]
                s.init = True
            return
        dt = min(ts - s.ts if stamped else t - s.t, 0.05)
        s.t, s.ts = t, ts
        qi = (-q[0], -q[1], -q[2], q[3])
        g_b = qrot(qi, (0.0, 0.0, -P['gravity']))
        s.g_b = g_b
        a = [f[0] + g_b[0] - s.bias[0], f[1] + g_b[1] - s.bias[1], f[2] + g_b[2]]
        s.araw = [x for x in s.araw if x[0] > t - P['impact_window']] + [(t, math.hypot(a[0], a[1]))]
        s.hist = (s.hist + [a])[-5:]
        if len(s.hist) >= 3:
            for k in range(3):
                med = sorted(h[k] for h in s.hist)[len(s.hist) // 2]
                if abs(a[k] - med) > P['acc_spike']:
                    a[k] = med
        k = min(1.0, dt / P['acc_tau'])
        s.a_f = [s.a_f[0] + k * (a[0] - s.a_f[0]), s.a_f[1] + k * (a[1] - s.a_f[1])]
        wx, wy, wz = gyro
        v = s.v
        # dv/dt = a - w x v  (body frame)
        dv = (a[0] - (wy * v[2] - wz * v[1]), a[1] - (wz * v[0] - wx * v[2]), a[2] - (wx * v[1] - wy * v[0]))
        v = [v[0] + dv[0] * dt, v[1] + dv[1] * dt, v[2] + dv[2] * dt]
        v[2] -= v[2] * min(1.0, 2.0 * dt)               # ground vehicle: no sustained normal velocity
        if v_ekf is None:
            s.v = v
            return
        ex, ey = v_ekf[0] - v[0], v_ekf[1] - v[1]
        s.innov = math.hypot(ex, ey)
        if s.coupled and not ctx.get('cmd_steady', True):
            v[0], v[1] = v_ekf[0], v_ekf[1]
            s.t_over = None
        elif s.coupled:
            if s.innov > P['decouple_gate']:
                s.t_over = t if s.t_over is None else s.t_over
            else:
                s.t_over = None
            calm = math.hypot(wx, wy) < P['rock_gyro'] and math.hypot(v[0], v[1]) < P['decouple_vmax']
            if s.t_over is not None and t - s.t_over >= P['decouple_hold'] and calm:
                s.coupled, s.t_dec, s.t_agree, s.t_over = False, t, None, None
            elif s.t_over is not None and t - s.t_over >= P['decouple_hold']:
                v[0], v[1] = v_ekf[0], v_ekf[1]     # disagreement it may not explain (rocking, not "stopped"): re-sync
                s.t_over = None
            elif s.t_over is None:             # innovation gating: no pull while it is above the gate
                k = min(1.0, P['k_track'] * dt)
                v[0] += k * ex
                v[1] += k * ey
                s.bias[0] -= P['k_bias'] * ex * dt
                s.bias[1] -= P['k_bias'] * ey * dt
        else:
            agree = s.innov < P['recouple_gate']
            consistent = (ctx.get('lsq_rms', 1.0) < P['lsq_rms_ok'] and not ctx.get('any_sat', False)
                          and not ctx.get('any_droop', False))
            if agree or consistent:
                s.t_agree = s.t_agree if s.t_agree is not None else t
            else:
                s.t_agree = None
            if ((s.t_agree is not None and t - s.t_agree >= P['recouple_hold']) or ctx.get('stop_cmd', False)
                    or t - s.t_dec > P['decouple_max_s'] or math.hypot(v[0], v[1]) > P['decouple_vmax'] + 0.02):
                s.coupled, s.t_dec = True, None
                v[0], v[1] = v_ekf[0], v_ekf[1]
            else:
                if ctx.get('wheels_stopped', False) and math.sqrt(wx * wx + wy * wy + wz * wz) < P['zupt_gyro']:
                    k = min(1.0, P['zupt_gain'] * dt)       # zero-velocity update: wheels stopped, body quiet
                    v[0] -= k * v[0]
                    v[1] -= k * v[1]
                vmax = max(math.hypot(*v_ekf), ctx.get('v_req', 0.0)) + P['v_bound_margin']
                vn = math.hypot(v[0], v[1])
                if vn > vmax:
                    v[0], v[1] = v[0] * vmax / vn, v[1] * vmax / vn
        s.v = v


class Detector:
    """Pure-python core (no ROS): step(t, inp) -> per-wheel signals and states. Replayable offline."""

    def __init__(s, params=None):
        P = dict(DEFAULTS)
        P.update(params or {})
        if isinstance(P['t_on'], dict):
            P['t_on'] = dict(DEFAULTS['t_on'], **P['t_on'])
        s.P = P
        s.obs = Observer(P)
        s.t = None
        s.slip_f = [0.0] * 4
        s.vref = None
        s.t_brake = None
        s.skid_t = None
        s.ve_hist = []
        s.cm_prev = None
        s.t_cmd_step = None
        s.steer_prev = None
        s.t_steer_moving = None
        s.t_width_moving = None
        s.load_f = [None] * 4
        s.state = ['OK'] * 4
        s.since = [0.0] * 4
        s.cand = [None] * 4          # (state, t_first_seen)
        s.off_t = [None] * 4
        s.droop = [False] * 4
        s.events = []                # (t, wheel, old, new)

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def lsq_twist(w, steer, xy, r):
        """4-module least squares (vx, vy, wz) and rms residual, as swerve_odometry.py."""
        # normal equations of A [vx vy wz] = b, A rows [1 0 -y], [0 1 x]
        n = 0
        S = [[0.0] * 3 for _ in range(3)]
        B = [0.0] * 3
        rows = []
        for i in range(4):
            x, y = xy[i]
            v = w[i] * r
            for row, bb in (((1.0, 0.0, -y), v * math.cos(steer[i])), ((0.0, 1.0, x), v * math.sin(steer[i]))):
                rows.append((row, bb))
                for a in range(3):
                    B[a] += row[a] * bb
                    for c in range(3):
                        S[a][c] += row[a] * row[c]
                n += 1
        sol = solve3(S, B)
        if sol is None:
            return (0.0, 0.0, 0.0), 0.0
        res = sum((row[0] * sol[0] + row[1] * sol[1] + row[2] * sol[2] - bb) ** 2 for row, bb in rows)
        return tuple(sol), math.sqrt(res / n)

    def torque(s, inp, i):
        """-> (ratio |tau|/tau_max or None, tau N m or None, source, saturated, per_wheel)."""
        P = s.P
        src = P['torque_source']
        if src == 'auto' and inp.get('degraded'):
            src = 'current'          # real robot: the current sense is the only torque measurement
        cur = inp.get('current')
        if src in ('auto', 'current') and cur is not None and cur[i] is not None:
            mo = inp.get('motor')
            tmax = mo['tau_avail'][i] if mo is not None and mo.get('tau_avail') and mo['tau_avail'][i] > 0.01 \
                else P['current_stall_torque']
            tau = max(0.0, abs(cur[i]) - P['current_i0']) * P['current_kout']
            ratio = tau / tmax
            per = mo.get('per_wheel', True) if mo is not None else True   # sim motor model: common load sharing
            return ratio, tau, 'current', ratio > 0.9, per
        if src == 'current':
            return None, None, 'none', False, False
        mo = inp.get('motor')
        if src in ('auto', 'motor') and mo is not None:
            tau = mo['tau_load'][i]
            tmax = mo['tau_avail'][i] if mo.get('tau_avail') and mo['tau_avail'][i] > 0.05 else None
            if tmax is None:
                tmax = P['effort_limit']
            lim = bool(mo.get('limited', [False] * 4)[i])
            per = mo.get('per_wheel', True)
            return abs(tau) / tmax, tau, 'motor', lim or abs(tau) / tmax > 0.9, per
        eff = inp.get('effort')
        if src in ('auto', 'effort') and eff is not None and eff[i] is not None and math.isfinite(eff[i]):
            ratio = abs(eff[i]) / P['effort_limit']
            return ratio, eff[i], 'effort', ratio > 0.9, True
        return None, None, 'none', False, False

    # ---------------------------------------------------------------- main step
    def step(s, t, inp):
        """inp keys: w[4] rad/s, steer[4] rad, spring[4] m (or None), effort[4] (or None), cmd[4] rad/s (or None),
        xy[4] (x, y) wheel centres in base_footprint, ekf (vx, vy, wz) or None, imu dict(roll, pitch, wz) or None,
        tof[4] m (or None), tof_exp[4] m (or None), motor dict or None, wdot (left, right) width arm speeds m/s
        (outward +; optional, default 0)."""
        P = s.P
        r = P['wheel_radius']
        dt = 0.0 if s.t is None else max(0.0, min(t - s.t, 0.1))
        s.t = t
        w, steer, xy = inp['w'], inp['steer'], inp['xy']
        wdot = inp.get('wdot') or (0.0, 0.0)
        arm = [SIGNS[i][1] * wdot[0 if SIGNS[i][1] > 0 else 1] for i in range(4)]   # wheel-centre y speed in the body
        we = inp.get('w_ekf') or w          # wheel speeds time-aligned with the EKF twist (Core.w_for_ekf)
        (lvx, lvy, lwz), rms = s.lsq_twist(w, steer, xy, r)
        ekf = inp.get('ekf')
        imu = inp.get('imu')
        if ekf is None:
            ekf = (lvx, lvy, lwz)
        wz = imu['wz'] if imu is not None and imu.get('wz') is not None else ekf[2]
        # slowest gripping wheel: k_i = rim_i / (EKF contact speed along the wheel), driven wheels not at full droop,
        # only while the motors drive (not brake). A rigid body cannot outrun a driven wheel that grips.
        # skid reference. The motors cannot brake the body faster than a_body_max (+ gravity on a slope) unless
        # something else stops it, and then the IMU sees the hit (> impact_acc). With a true-reading IMU (real BMI088,
        # sim imu_accel_source:=kinematic) ordinary 0.6 m/s^2 ramp stops also peak at 1.00-1.13 m/s^2 raw (50 Hz
        # command ripple): harmless, the skid trigger below also needs a command step (imu_check/SWITCH_PLAN.md).
        # Wheel odometry dropping faster than that while braking, with no
        # impact, means the wheels locked and the body slides on: from then on the reference is the body speed
        # decayed by the IMU's measured deceleration (accurate while sliding: no wheel torque), clamped to
        # [a_slide_min, a_lim], until the wheels catch up, the IMU sees an impact or skid_max_s passes.
        # Ramp-rate skids (wheel decel under a_lim, e.g. a 0.6 m/s^2 ramp stop on mu 0.05) are not seen.
        ex, ey = ekf[0], ekf[1]
        cmd = inp.get('cmd')
        if P['vref_limit']:
            mov = [i for i in range(4) if abs(w[i] * r) > P['slip_v_eps']]
            brk = cmd is not None and len(mov) >= 2 and sum(
                1 for i in mov if cmd[i] * w[i] <= 0 or abs(cmd[i] * r) < abs(w[i] * r) - 0.01) * 2 > len(mov)
            if brk:
                s.t_brake = t
            braking = s.t_brake is not None and t - s.t_brake < P['brake_hold']
            rp = (imu['roll'], imu['pitch']) if imu is not None else (0.0, 0.0)
            ve, vr = math.hypot(ex, ey), (math.hypot(*s.vref) if s.vref is not None else 0.0)
            # gravity along the direction of travel (body frame): uphill it adds to the braking, downhill not
            ux, uy = (s.vref[0] / vr, s.vref[1] / vr) if vr > 1e-3 else ((ex / ve, ey / ve) if ve > 1e-3 else (1.0, 0.0))
            g_al = s.obs.g_b[0] * ux + s.obs.g_b[1] * uy
            a_lim = P['a_body_max'] + max(0.0, -g_al)
            impact = s.obs.a_peak(t) > max(a_lim, P['impact_acc'])
            cm = sum(abs(c) for c in cmd) / 4 * r if cmd is not None else 0.0
            s.ve_hist = [h for h in s.ve_hist if h[0] >= t - P['skid_window']] + [(t, ve, ex, ey, cm)]
            h0 = s.ve_hist[0]
            ve_m = sorted(h[1] for h in s.ve_hist[-3:])[len(s.ve_hist[-3:]) // 2]     # one-sample glitches out
            if s.cm_prev is not None and s.cm_prev - cm > P['skid_cmd_step'] * a_lim * max(dt, 0.005):
                s.t_cmd_step = t            # the command stepped down (hard stop, ramp bypassed), not a ramp
            s.cm_prev = cm
            cmd_step = s.t_cmd_step is not None and t - s.t_cmd_step < P['skid_cmd_window']
            if s.vref is None or dt <= 0 or impact:
                s.skid_t = None
            elif s.skid_t is None:
                tw = t - h0[0]
                # ... and the command itself dropped that fast (hard stop / ramp bypass): a ramp stop the wheels
                # follow is not a skid trigger, whatever the encoders do
                if braking and tw > 0.5 * P['skid_window'] and h0[1] - ve_m > a_lim * tw + P['skid_margin'] \
                        and cmd_step and h0[1] > 2 * P['still_v']:
                    s.skid_t = t                # wheels dropped faster than the body can: the body slowed <= a_lim
                    k = max(h0[1] - a_lim * tw, 0.0) / h0[1]
                    s.vref = [h0[2] * k, h0[3] * k]
                    vr = math.hypot(*s.vref)
            elif ve >= vr - 0.01 or t - s.skid_t > P['skid_max_s'] or vr < 0.01:
                s.skid_t = None
            if s.skid_t is None:
                s.vref = [ex, ey]
            else:
                ux, uy = s.vref[0] / vr, s.vref[1] / vr
                af = s.obs.a_f
                # a slide on flat ground decelerates at least at mu g; less only where gravity drives it downhill
                a_min = max(P['a_slide_min'], P['a_slide_flat'] - max(0.0, g_al))
                a_dec = clamp(-(af[0] * ux + af[1] * uy), a_min, a_lim)
                vn = max(vr - a_dec * dt, 0.0)
                s.vref = [ux * vn, uy * vn]
            ex, ey = s.vref
        kmin, ks = 1.0, []
        if P['kmin_ref'] and cmd is not None:
            for i in range(4):
                x, y = xy[i]
                el = (ekf[0] - wz * y) * math.cos(steer[i]) + (ekf[1] + wz * x + arm[i]) * math.sin(steer[i])   # gyro yaw rate
                rim, rq = we[i] * r, cmd[i] * r
                if abs(rq) > P['cmd_min_v'] and abs(el) > P['slip_v_eps'] and not s.droop[i] \
                        and abs(rq) >= abs(rim) - 0.02 and rq * el > 0:
                    ks.append(clamp(rim / el, 0.0, 1.0))
            if ks and min(ks) < P['kmin_apply']:
                kmin = min(ks)
        lim = abs(ex - ekf[0]) + abs(ey - ekf[1]) > 0.005
        vx, vy = ex * kmin, ey * kmin
        src_v = ('ekf_lim' if lim else 'ekf') + ('' if kmin > 0.999 else '*kmin')
        if s.obs.t is not None and not s.obs.coupled and math.hypot(*s.obs.v[:2]) < math.hypot(vx, vy) \
                and t - s.obs.t_dec >= P['observer_confirm']:
            vx, vy, src_v = s.obs.v[0], s.obs.v[1], 'observer'
        body_v = math.hypot(vx, vy)
        n_driven = sum(1 for c in cmd if abs(c) * r > P['cmd_min_v']) if cmd is not None else 4
        if s.steer_prev is not None and dt > 0 and \
                max(abs(a - b) for a, b in zip(steer, s.steer_prev)) / dt > P['steer_moving']:
            s.t_steer_moving = t
        s.steer_prev = list(steer)
        steer_settled = s.t_steer_moving is None or t - s.t_steer_moving > P['steer_settle']
        if max(abs(d) for d in wdot) > P['width_moving']:
            s.t_width_moving = t
        width_settled = s.t_width_moving is None or t - s.t_width_moving > P['width_settle']
        a_slip = 1.0 - math.exp(-dt / P['slip_tau']) if dt > 0 else 1.0
        a_load = 1.0 - math.exp(-dt / P['torque_tau']) if dt > 0 else 1.0
        wheels = []
        for i in range(4):
            x, y = xy[i]
            th = steer[i]
            cx, cy = vx - wz * y, vy + wz * x + arm[i]
            ux, uy = math.cos(th), math.sin(th)
            v_long = cx * ux + cy * uy
            v_lat = -cx * uy + cy * ux
            ex_long = ekf[0] - ekf[2] * y, ekf[1] + ekf[2] * x + arm[i]
            v_long_ekf = ex_long[0] * ux + ex_long[1] * uy
            rim = w[i] * r
            rim_e = we[i] * r                # the rim speed at the time the ground reference describes
            den = max(abs(rim_e), abs(v_long))
            slip = (rim_e - v_long) / den if den > P['slip_v_eps'] else 0.0
            den_e = max(abs(rim_e), abs(v_long_ekf))
            slip_ekf = (rim_e - v_long_ekf) / den_e if den_e > P['slip_v_eps'] else 0.0
            s.slip_f[i] += a_slip * (slip - s.slip_f[i])
            ratio, tau, tsrc, sat, per = s.torque(inp, i)
            if ratio is not None:
                s.load_f[i] = ratio if s.load_f[i] is None else s.load_f[i] + a_load * (ratio - s.load_f[i])
            else:
                s.load_f[i] = None
            load = s.load_f[i]
            # spring
            sp = inp.get('spring')
            q = sp[i] if sp is not None else None
            if q is not None:
                gap = q - P['spring_lower']
                s.droop[i] = gap < (P['droop_off'] if s.droop[i] else P['droop_on'])
            else:
                s.droop[i] = False
            # ToF
            tofs = inp.get('tof')
            tr = tofs[i] if tofs is not None else None
            te = inp.get('tof_exp')[i] if inp.get('tof_exp') is not None else None
            tof_long = None
            if tr is not None and te is not None:
                tof_long = (tr == math.inf) or (math.isfinite(tr) and tr > te + P['tof_long'])
            # commanded? (STUCK/BLOCKED only while >= min_driven modules are driven: the swerve driver holds a
            # module's wheel while it still steers, e.g. at the start of a spin, and the others then strain)
            rq = cmd[i] * r if cmd is not None else None
            driven = abs(rq) > P['cmd_min_v'] if rq is not None else abs(rim) > P['cmd_min_v']
            driven = driven and n_driven >= P['min_driven']
            driven_new = driven and steer_settled and width_settled   # raising STUCK / BLOCKED also needs settled
            #                                                           steering and a still width mechanism
            # body still: the wheel-based EKF OR the IMU observer says stopped (a body moving while the wheels
            # stand still is a skid, which BLOCKED/STUCK do not need to cover)
            corner_v = math.hypot(cx, cy)
            still = corner_v < P['still_v'] and body_v < P['still_v'] and abs(wz) < P['still_wz']
            sf = s.slip_f[i]
            # raw conditions
            hanging = s.droop[i] and (tof_long if P['hanging_needs_tof'] else (tof_long is not False)) \
                and (not per or load is None or load < P['hanging_load'])
            not_turning = rq is not None and abs(rim) < max(P['blocked_frac'] * abs(rq), P['blocked_v'])
            blocked = driven_new and rq is not None and not_turning and still and \
                (load is None or load > P['blocked_load'])
            spin = sf * (1.0 if rim >= 0 else -1.0)          # > 0: the rim runs ahead of the ground
            stuck_t = driven_new and spin > P['stuck_slip'] and still and \
                (load is not None and (load > P['stuck_load'] or sat))
            stuck_s = driven_new and spin > (P['stuck_slip'] if load is None else P['stuck_slip_notorque']) and still
            stuck = stuck_t or stuck_s
            cur = s.state[i]
            slipping = abs(sf) > (P['slip_off'] if cur == 'SLIPPING' else P['slip_on'])
            raw = 'HANGING' if hanging else 'BLOCKED' if blocked else 'STUCK' if stuck else \
                'SLIPPING' if slipping else 'OK'
            # keep a current alarm state while its relaxed condition holds (hysteresis)
            hold = {'HANGING': s.droop[i] and tof_long is not False,
                    'BLOCKED': driven and not_turning and corner_v < 2 * P['still_v'],
                    'STUCK': driven and spin > P['slip_on'] and corner_v < 2 * P['still_v'],
                    'SLIPPING': slipping}.get(cur, False)
            s.update_state(i, t, raw, hold, 'STUCK_SLIP' if raw == 'STUCK' and not stuck_t else raw)
            wheels.append(dict(
                name=CORNERS[i], state=s.state[i], raw=raw, slip=round(sf, 3), slip_ekf=round(slip_ekf, 3),
                rim_v=round(rim, 4), ground_v=round(v_long, 4), lat_v=round(v_lat, 4), cmd_v=None if rq is None else round(rq, 4),
                steer=round(th, 3), spring=None if q is None else round(q, 4),
                spring_compression=None if q is None else round(q - P['spring_lower'], 4), full_droop=s.droop[i],
                tof=None if tr is None else (tr if math.isfinite(tr) else str(tr)),
                tof_expected=None if te is None else round(te, 4), tof_long=tof_long,
                torque=None if tau is None else round(tau, 4), load=None if load is None else round(load, 3),
                torque_saturated=sat, torque_source=tsrc,
                current_a=(round(inp['current'][i], 3) if inp.get('current') is not None and inp['current'][i] is not None
                           else None if inp.get('motor') is None or not inp['motor'].get('i_motor')
                           else inp['motor']['i_motor'][i]),
                since=round(t - s.since[i], 2)))
        rp = (imu['roll'], imu['pitch']) if imu is not None else (None, None)
        body = dict(vx=round(vx, 4), vy=round(vy, 4), wz=round(wz, 4), v_source=src_v, kmin=round(kmin, 3),
                    ekf=[round(e, 4) for e in ekf], observer=[round(e, 4) for e in s.obs.v[:2]],
                    observer_coupled=s.obs.coupled, innovation=round(s.obs.innov, 4),
                    wheel_lsq=[round(lvx, 4), round(lvy, 4), round(lwz, 4)], wheel_lsq_rms=round(rms, 4),
                    roll=None if rp[0] is None else round(rp[0], 4), pitch=None if rp[1] is None else round(rp[1], 4))
        stuck_any = any(st in P['stuck_states'] for st in s.state)
        return dict(t=round(t, 3), stuck=stuck_any, states=list(s.state), wheels=wheels, body=body)

    def observer_ctx(s, inp):
        """context for the observer's recouple rule from the latest inputs."""
        (_, _, _), rms = s.lsq_twist(inp['w'], inp['steer'], inp['xy'], s.P['wheel_radius'])
        sat = False
        for i in range(4):
            ratio, _, _, st, _ = s.torque(inp, i)
            sat = sat or st or (ratio is not None and ratio > s.P['stuck_load'] + 0.2)
        cmd = inp.get('cmd')
        stop = cmd is not None and all(abs(c) * s.P['wheel_radius'] < 0.005 for c in cmd) and \
            all(abs(x) * s.P['wheel_radius'] < 0.005 for x in inp['w'])
        r = s.P['wheel_radius']
        return dict(lsq_rms=rms, any_sat=sat, any_droop=any(s.droop), stop_cmd=stop,
                    cmd_steady=inp.get('cmd_steady', True),
                    wheels_stopped=all(abs(x) * r < 0.01 for x in inp['w']),
                    v_req=max(abs(c) for c in cmd) * r if cmd is not None else 0.0)

    def update_state(s, i, t, raw, hold, ton_key=None):
        P = s.P
        cur = s.state[i]
        if raw == cur:
            s.cand[i] = None
            s.off_t[i] = None
            return
        # a higher-priority (or any alarm while OK) candidate must persist t_on to switch in
        if raw != 'OK' and (PRIORITY[raw] > PRIORITY[cur] or not hold):
            if s.cand[i] is None or s.cand[i][0] != raw:
                s.cand[i] = (raw, t)
            if t - s.cand[i][1] >= P['t_on'][ton_key or raw] - 1e-9:
                s.set(i, t, raw)
            return
        s.cand[i] = None
        # leaving an alarm: needs its relaxed condition false for t_off
        if hold:
            s.off_t[i] = None
            return
        if s.off_t[i] is None:
            s.off_t[i] = t
        if t - s.off_t[i] >= P['t_off'] - 1e-9:
            s.set(i, t, raw if raw != cur else 'OK')

    def set(s, i, t, new):
        s.events.append((round(t, 3), CORNERS[i], s.state[i], new))
        s.state[i] = new
        s.since[i] = t
        s.cand[i] = None
        s.off_t[i] = None


def solve3(S, B):
    import copy
    M = copy.deepcopy(S)
    b = list(B)
    for c in range(3):
        p = max(range(c, 3), key=lambda k: abs(M[k][c]))
        if abs(M[p][c]) < 1e-12:
            return None
        M[c], M[p] = M[p], M[c]
        b[c], b[p] = b[p], b[c]
        for k in range(3):
            if k != c:
                f = M[k][c] / M[c][c]
                for j in range(3):
                    M[k][j] -= f * M[c][j]
                b[k] -= f * b[c]
    return [b[k] / M[k][k] for k in range(3)]


def tof_expected(t, q, z_ground, cone_half, n=5):
    """Shortest range of a cone of rays (frame +x axis, half-angle cone_half) to the plane z = z_ground, all in
    base_footprint. t translation, q (x, y, z, w) rotation of the ToF frame. None if no ray hits the plane."""
    best = None
    for a in range(n):
        for b in range(n):
            ay = -cone_half + 2 * cone_half * a / (n - 1)
            az = -cone_half + 2 * cone_half * b / (n - 1)
            d = (math.cos(ay) * math.cos(az), math.sin(az) * math.cos(ay), -math.sin(ay))
            dw = qrot(q, d)
            if dw[2] < -0.05:
                rr = (z_ground - t[2]) / dw[2]
                if rr > 0 and (best is None or rr < best):
                    best = rr
    return best


# ==================================================================== real-sensor degradation
class Degrader:
    """Turns ideal sim joint states + motor current into what the Jetson gets from the Teensy 4.1:
      encoder   wheel position -> counts (enc_cpr per rev); speed = counts in each enc_window / window (held)
      current   VNH5019 CS (cs_v_per_a) -> 1 ms RC -> ADC (adc_vref, adc_bits) with a fixed per-channel gain error
                (+-cs_gain_err) and cs_noise_a RMS noise; the sim current is the motor model's i_motor (10 Hz, held)
      link      packets at link_rate, each delayed U(link_latency) and dropped with probability link_drop
    Steering angle and spring travel pass through (sampled into the same packets)."""

    def __init__(s, P):
        import random
        s.P = P
        s.rng = random.Random(int(P['degrade_seed']))
        s.gain = [1.0 + s.rng.uniform(-P['cs_gain_err'], P['cs_gain_err']) for _ in range(4)]
        s.cnt_prev = None
        s.t_win = None
        s.w_enc = [0.0] * 4
        s.t_pkt = None
        s.queue = []                 # (deliver_t, packet)
        s.i_true = None
        s.i_rc = [0.0] * 4
        s.t_rc = None
        s.latest = None

    def counts(s, pos):
        return [math.floor(p * s.P['enc_cpr'] / (2 * math.pi)) for p in pos]

    def on_current(s, t, i_motor):
        s.i_true = [abs(x) for x in i_motor]

    def on_js(s, t, js):
        """js: dict(w, pos, steer, spring, width) ideal. Generates the packets due up to t."""
        P = s.P
        s.latest = js
        if s.t_win is None:
            s.t_win, s.cnt_prev, s.t_pkt = t, s.counts(js['pos']), t
            return
        while t - s.t_win >= P['enc_window'] - 1e-9:     # encoder window(s) closed
            c = s.counts(js['pos'])
            dtw = max(t - s.t_win, P['enc_window'])
            s.w_enc = [(c[i] - s.cnt_prev[i]) * 2 * math.pi / P['enc_cpr'] / dtw for i in range(4)]
            s.cnt_prev, s.t_win = c, t
        while t - s.t_pkt >= 1.0 / P['link_rate'] - 1e-9:
            s.t_pkt += 1.0 / P['link_rate']
            cur = None
            if s.i_true is not None:
                lsb = P['adc_vref'] / (2 ** P['adc_bits']) / P['cs_v_per_a']
                a = 1.0 if s.t_rc is None else 1.0 - math.exp(-(s.t_pkt - s.t_rc) / P['cs_rc_tau'])
                s.t_rc = s.t_pkt
                cur = []
                for k in range(4):
                    s.i_rc[k] += a * (s.i_true[k] - s.i_rc[k])
                    v = s.gain[k] * s.i_rc[k] + s.rng.gauss(0.0, P['cs_noise_a'])
                    cur.append(min(max(round(v / lsb) * lsb, 0.0), P['adc_vref'] / P['cs_v_per_a']))
            if s.rng.random() < P['link_drop']:
                continue
            pk = dict(w=list(s.w_enc), steer=list(js['steer']), spring=js['spring'], width=js['width'], current=cur,
                      ts=s.t_pkt)
            s.queue.append((s.t_pkt + s.rng.uniform(*P['link_latency']), pk))

    def due(s, t):
        out = [pk for d, pk in s.queue if d <= t]
        s.queue = [(d, pk) for d, pk in s.queue if d > t]
        return out


# ==================================================================== input bookkeeping (shared by node and replay)
class Core:
    """Latest inputs + the Detector. The ROS node (and the offline replay) call on_*() with plain values and
    tick() at `rate`; everything time-based uses the caller's clock t (s)."""

    def __init__(s, params=None, stale=0.3, cone_half=0.2356):
        s.det = Detector(params)
        s.P = s.det.P
        s.stale = stale
        s.cone_half = cone_half
        s.js = s.ekf = s.imu = s.cmd = s.motor = None
        s.tof = [None] * 4
        s.tof_t = [None] * 4
        s.xy = [(sx * s.P['half_wheelbase'], sy * s.P['half_track_home']) for sx, sy in SIGNS]
        s.tof_exp = [None] * 4
        s.last_out = None
        s.deg = Degrader(s.P) if s.P['degrade'] else None
        s.current = None
        s.ideal_w = None
        s.t_cmd_change = -1e9
        s.odom_t = None
        s.w_hist = collections.deque(maxlen=64)     # (sample time, wheel speeds) as received, for time alignment
        s.wdot = [0.0, 0.0]                         # width arm speeds (left, right), m/s outward, low-passed
        s.w_prev = None                             # (time, (left, right)) of the last width sample
        s.wz_hist = collections.deque(maxlen=64)    # (receipt time, gyro yaw rate), for time alignment

    def deliver(s, t):
        if s.deg is None:
            return
        for pk in s.deg.due(t):
            s.js = dict(t=t, w=pk['w'], steer=pk['steer'], spring=pk['spring'], effort=None, width=pk['width'])
            s.width_rate(t, pk['width'])
            s.w_hist.append((t, pk['w']))   # /joint_states on the robot are stamped at read(), not at the Teensy frame
            if pk['current'] is not None:
                s.current = (t, pk['current'])

    def on_js(s, t, names, pos, vel, eff, stamp=None, sample_t=None):
        """t: receipt time (the detector's clock); stamp: the header stamp (on the robot: the ros2_control read()
        time), if known; sample_t: sim-only, when the plant sample was taken (the Teensy's clock).
        The sim-only Degrader closes its encoder windows on the sample clock (sample_t, else stamp), as the Teensy does
        on its own clock: windows on receipt times turn the Jetson's read()/link jitter into wheel-speed errors of
        up to +-50 % in one 20 ms window, which the real robot does not have (firmware: speed = counts / window)."""
        idx = {n: k for k, n in enumerate(names)}
        need = [c + '_wheel_joint' for c in CORNERS] + [c + '_steer_joint' for c in CORNERS]
        if not all(n in idx for n in need) or len(vel) < len(names):
            return
        g = lambda arr, n: (arr[idx[n]] if n in idx and len(arr) == len(names) else None)  # noqa: E731
        sp = [g(pos, c + '_suspension_joint') for c in CORNERS]
        if s.deg is not None:
            s.ideal_w = [vel[idx[c + '_wheel_joint']] for c in CORNERS]
            ts = sample_t if sample_t is not None and t - 0.5 < sample_t <= t + 1e-6 else \
                t if stamp is None or not (t - 0.5 < stamp <= t + 1e-6) else stamp
            s.deg.on_js(ts, dict(pos=[pos[idx[c + '_wheel_joint']] for c in CORNERS],
                                steer=[pos[idx[c + '_steer_joint']] for c in CORNERS],
                                spring=sp if sp[0] is not None else None,
                                width=(g(pos, 'width_left_joint'), g(pos, 'width_right_joint'))))
            s.deliver(t)
            return
        s.js = dict(t=t, w=[vel[idx[c + '_wheel_joint']] for c in CORNERS],
                    steer=[pos[idx[c + '_steer_joint']] for c in CORNERS],
                    spring=sp if sp[0] is not None else None,
                    effort=[g(eff, c + '_wheel_joint') for c in CORNERS] if len(eff) == len(names) else None,
                    width=(g(pos, 'width_left_joint'), g(pos, 'width_right_joint')))
        s.w_hist.append((t if stamp is None or not (t - 0.5 < stamp <= t + 1e-6) else stamp, s.js['w']))
        s.width_rate(s.w_hist[-1][0], s.js['width'])
        if s.js['width'][0] is not None and s.tof_exp == [None] * 4:
            wl = s.js['width'][0]
            wr = s.js['width'][1] if s.js['width'][1] is not None else wl
            s.xy = [(sx * s.P['half_wheelbase'], sy * (s.P['half_track_home'] + (wl if sy > 0 else wr)))
                    for sx, sy in SIGNS]

    def width_rate(s, t, width):
        """low-passed finite-difference rate of the width arms (no width joints: stays 0)."""
        if width is None or width[0] is None:
            return
        wl = width[0]
        wr = width[1] if width[1] is not None else wl
        if s.w_prev is not None:
            dt = t - s.w_prev[0]
            if 1e-4 < dt < 0.5:
                a = 1.0 - math.exp(-dt / s.P['width_rate_tau'])
                for k, v in enumerate((wl, wr)):
                    s.wdot[k] += a * ((v - s.w_prev[1][k]) / dt - s.wdot[k])
            elif dt >= 0.5:
                s.wdot = [0.0, 0.0]
        if s.w_prev is None or t - s.w_prev[0] > 1e-4:
            s.w_prev = (t, (wl, wr))

    def on_odom(s, t):
        """wheel odometry heartbeat: without fresh /odom the EKF only dead-reckons its acceleration state."""
        s.odom_t = t

    def on_ekf(s, t, vx, vy, wz, stamp=None):
        """t receipt time; stamp: the twist's time of validity (header stamp), if known."""
        s.deliver(t)
        if s.deg is not None and s.ideal_w is not None and s.js is not None:
            # the real EKF would see the degraded wheel speeds: add their least-squares difference
            r = s.P['wheel_radius']
            (dx, dy, _), _ = Detector.lsq_twist(s.js['w'], s.js['steer'], s.xy, r)
            (ix, iy, _), _ = Detector.lsq_twist(s.ideal_w, s.js['steer'], s.xy, r)
            vx, vy = vx + dx - ix, vy + dy - iy
        s.ekf = (t, (vx, vy, wz), t if stamp is None or not (t - 0.5 < stamp <= t + 1e-6) else stamp)

    def on_imu(s, t, q, f, g, stamp=None):
        """t receipt time; stamp: the IMU sample time (header stamp; on the robot the Teensy's SPI read time mapped to
        ROS time), if known. The observer integrates over sample intervals: the receipt intervals jitter by the
        Teensy frame wait (0-10 ms) and the USB link (2-5 ms), up to 2 samples arrive in one frame, and each
        sample's accel x a jittered receipt dt is an integration error that random-walks the observer away from the
        EKF (it then 'decouples' and reports a still body at full speed: false SLIPPING / STUCK)."""
        s.deliver(t)
        r, p, _ = rpy_of(q)
        s.imu = (t, dict(roll=r, pitch=p, wz=g[2]))
        s.wz_hist.append((t, g[2]))
        inp = s.inputs(t)
        ekf = inp['ekf'][:2] if inp is not None and inp['ekf'] is not None else None
        ctx = s.det.observer_ctx(inp) if inp is not None else {}
        # only stamp differences are used: a stamp a little ahead of our clock (/clock granularity) is still valid
        s.det.obs.imu(t, q, f, g, ekf, ctx, None if stamp is None or not (t - 0.5 < stamp <= t + 0.05) else stamp)

    def on_cmd(s, t, data):
        if len(data) == 4:
            if s.cmd is None or max(abs(a - b) for a, b in zip(data, s.cmd[1])) * s.P['wheel_radius'] > 0.004:
                s.t_cmd_change = t
            s.cmd = (t, list(data))

    def on_motor(s, t, d):
        if not d.get('enabled', True) or 'tau_load' not in d:
            return
        tl = d['tau_load']
        if s.deg is not None and d.get('i_motor'):
            s.deg.on_current(t, d['i_motor'])
        s.motor = (t, dict(tau_load=tl, tau_avail=d.get('tau_avail'), i_motor=d.get('i_motor'),
                           limited=d.get('limited', [False] * 4),
                           per_wheel=(max(tl) - min(tl)) > 1e-3 or d.get('load_sharing') == 'per_wheel'))

    def on_tof(s, t, i, r):
        s.tof[i] = r
        s.tof_t[i] = t

    def set_geometry(s, xy=None, wheel_z=None, tof_tf=None):
        """xy: 4 wheel centres (x, y) in the base frame; wheel_z: 4 wheel-centre heights; tof_tf: 4 x (t, q) or None."""
        if xy:
            s.xy = list(xy)
        if wheel_z and len(wheel_z) == 4 and tof_tf:
            # ground under the body: mean of the two middle wheel-contact heights (a hanging wheel is ignored)
            zs = sorted(z - s.P['wheel_radius'] for z in wheel_z)
            zg = 0.5 * (zs[1] + zs[2])
            s.tof_exp = [tof_expected(tt[0], tt[1], zg, s.cone_half) if tt is not None else None for tt in tof_tf]

    def inputs(s, t):
        s.deliver(t)
        if s.js is None or t - s.js['t'] > s.stale:
            return None
        fresh = lambda x, lim=s.stale: x is not None and t - x[0] < lim  # noqa: E731
        tof = [s.tof[i] if s.tof_t[i] is not None and t - s.tof_t[i] < 0.5 else None for i in range(4)]
        return dict(w=s.js['w'], steer=s.js['steer'], spring=s.js['spring'], effort=s.js['effort'],
                    cmd=s.cmd[1] if fresh(s.cmd, 1.0) else None, xy=s.xy,
                    ekf=s.ekf[1] if fresh(s.ekf) and (s.odom_t is None or t - s.odom_t < s.stale) else None,
                    imu=s.imu_aligned(t) if fresh(s.imu) else None,
                    tof=tof if any(x is not None for x in tof) else None, tof_exp=s.tof_exp,
                    motor=s.motor[1] if fresh(s.motor, s.P['motor_timeout']) else None,
                    current=s.current[1] if fresh(s.current) else None, degraded=s.deg is not None,
                    w_ekf=s.w_for_ekf(), wdot=tuple(s.wdot),
                    cmd_steady=t - s.t_cmd_change >= s.P['cmd_steady_s'])

    def imu_aligned(s, t):
        """Latest IMU values, with the yaw rate time-aligned to the rest of the ground reference: the contact speed is
        EKF twist + gyro yaw x lever arm, compared with the rim speed held against the EKF (w_for_ekf, d_ekf older).
        So with ekf_time_align the gyro is taken d_ekf older as well (a fresh gyro against EKF-aligned rims leads them
        on a spin ramp: slip -0.4, false SLIPPING). Default (ekf_time_align off) or d_ekf = 0: the newest."""
        d = max(0.0, s.ekf[0] - s.ekf[2]) if s.ekf is not None and s.P['ekf_time_align'] else 0.0
        if d <= 1e-6 or not s.wz_hist:
            return s.imu[1]
        wz = next((w for tw, w in reversed(s.wz_hist) if tw <= t - d), s.wz_hist[0][1])
        return dict(s.imu[1], wz=wz)

    def w_for_ekf(s):
        """Wheel speeds to hold against the EKF twist. The EKF reaches us d_ekf = receipt - header stamp late; the
        wheel speeds it was built from are that much older than the ones we hold. So take the newest wheel sample
        not after (receipt of the newest joint state - d_ekf). With no known EKF delay (stamp = receipt) that is the
        newest sample, as before; slip is then not inflated by the EKF lag while the robot accelerates.
        Only with ekf_time_align (default off): else the newest wheel speeds, as before."""
        if s.ekf is None or s.js is None or not s.w_hist:
            return None
        if not s.P['ekf_time_align']:
            return s.js['w']
        d_ekf = s.ekf[0] - s.ekf[2]
        if d_ekf <= 1e-6:
            return s.js['w']
        target = s.js['t'] - d_ekf
        for tw, w in reversed(s.w_hist):
            if tw <= target + 1e-6:
                return w
        return s.w_hist[0][1]

    def tick(s, t):
        inp = s.inputs(t)
        if inp is None:
            return None
        s.last_out = s.det.step(t, inp)
        return s.last_out


# ==================================================================== ROS node
def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, JointState, LaserScan
    from std_msgs.msg import Bool, Float64MultiArray, String
    from tf2_ros import Buffer, TransformListener

    class TerrainProprioception(Node):
        def __init__(s):
            super().__init__('terrain_proprioception')
            p = {}
            for k, v in DEFAULTS.items():
                if k == 't_on':
                    p['t_on'] = {st: s.declare_parameter(f't_on_{st.lower()}', val).value for st, val in v.items()}
                elif k == 'stuck_states':
                    p[k] = tuple(s.declare_parameter(k, list(v)).value)
                else:
                    p[k] = s.declare_parameter(k, v).value
            s.base = s.declare_parameter('base_frame', 'base_footprint').value
            imu_topic = s.declare_parameter('imu_topic', '/imu/data').value
            s.core = Core(p, stale=s.declare_parameter('stale_s', 0.3).value,
                          cone_half=s.declare_parameter('tof_cone_half', 0.2356).value)
            s.P = s.core.P
            s.tfb = Buffer()
            s.tfl = TransformListener(s.tfb, s)
            s.pub = s.create_publisher(String, '/terrain/wheel_states', 10)
            s.pub_stuck = s.create_publisher(Bool, '/terrain/stuck', 10)
            s.pub_slip = s.create_publisher(Float64MultiArray, '/terrain/slip', 10)
            s.pub_diag = s.create_publisher(DiagnosticArray, '/diagnostics', 10)
            c = s.core
            s.create_subscription(JointState, '/joint_states',
                                  lambda m: c.on_js(s.now(), list(m.name), list(m.position), list(m.velocity),
                                                    list(m.effort), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                                  50)
            s.create_subscription(Odometry, '/odometry/filtered', lambda m: c.on_ekf(
                s.now(), m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z,
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), 20)
            s.create_subscription(Odometry, '/odom', lambda m: c.on_odom(s.now()), 20)
            s.create_subscription(Imu, imu_topic, lambda m: c.on_imu(
                s.now(), (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w),
                (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z),
                (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), qos_profile_sensor_data)
            s.create_subscription(Float64MultiArray, '/wheel_controller/commands', lambda m: c.on_cmd(s.now(), m.data), 10)
            s.create_subscription(String, '/motor_model/state', s.on_motor, 10)
            for i, tc in enumerate(TOF):
                s.create_subscription(LaserScan, f'/tof/{tc}_cliff', lambda m, i=i: c.on_tof(
                    s.now(), i, m.ranges[len(m.ranges) // 2]) if len(m.ranges) else None, qos_profile_sensor_data)
            s.k = 0
            s.create_timer(1.0 / s.P['rate'], s.tick)
            s.create_timer(1.0, s.update_geometry)
            s.Time = Time
            s.M = dict(DiagnosticArray=DiagnosticArray, DiagnosticStatus=DiagnosticStatus, KeyValue=KeyValue)
            s.Bool, s.String, s.F64A = Bool, String, Float64MultiArray
            s.get_logger().info(f'terrain_proprioception: imu {imu_topic}, torque_source {s.P["torque_source"]}')

        def now(s):
            return s.get_clock().now().nanoseconds * 1e-9

        def on_motor(s, m):
            try:
                s.core.on_motor(s.now(), json.loads(m.data))
            except (ValueError, TypeError, KeyError):
                pass

        def update_geometry(s):
            xy, zw, tt = [], [], []
            try:
                for c in CORNERS:
                    tr = s.tfb.lookup_transform(s.base, c + '_wheel', s.Time()).transform.translation
                    xy.append((tr.x, tr.y))
                    zw.append(tr.z)
            except Exception:
                return
            for c in TOF:
                try:
                    tf = s.tfb.lookup_transform(s.base, f'tof_{c}_cliff_link', s.Time()).transform
                    tt.append(((tf.translation.x, tf.translation.y, tf.translation.z),
                               (tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w)))
                except Exception:
                    tt.append(None)
            s.core.set_geometry(xy, zw, tt)

        def tick(s):
            out = s.core.tick(s.now())
            if out is None:
                return
            s.pub.publish(s.String(data=json.dumps(out)))
            s.pub_stuck.publish(s.Bool(data=bool(out['stuck'])))
            s.pub_slip.publish(s.F64A(data=[float(w['slip']) for w in out['wheels']]))
            for ev in s.core.det.events:
                # one call site per severity (rclpy refuses a severity change at the same call site)
                if ev[3] in ('STUCK', 'HANGING', 'BLOCKED'):
                    s.get_logger().warning(f'{ev[1]}: {ev[2]} -> {ev[3]}')
                else:
                    s.get_logger().info(f'{ev[1]}: {ev[2]} -> {ev[3]}')
            s.core.det.events.clear()
            s.k += 1
            if s.k % max(1, int(s.P['rate'] / 2)) == 0:
                s.publish_diag(out)

        def publish_diag(s, out):
            M = s.M
            arr = M['DiagnosticArray']()
            arr.header.stamp = s.get_clock().now().to_msg()
            lv = {'OK': 0, 'SLIPPING': 1, 'STUCK': 2, 'HANGING': 2, 'BLOCKED': 2}
            for w in out['wheels']:
                st = M['DiagnosticStatus'](name=f'terrain_proprioception: {w["name"]}', hardware_id='masqiller',
                                           message=w['state'])
                st.level = bytes([lv[w['state']]])
                st.values = [M['KeyValue'](key=k, value=str(w[k])) for k in
                             ('slip', 'slip_ekf', 'rim_v', 'ground_v', 'spring', 'full_droop', 'tof', 'tof_expected',
                              'tof_long', 'torque', 'load', 'torque_source', 'current_a')]
                arr.status.append(st)
            b = out['body']
            st = M['DiagnosticStatus'](name='terrain_proprioception: body', hardware_id='masqiller',
                                       message='STUCK' if out['stuck'] else 'OK')
            st.level = bytes([2 if out['stuck'] else 0])
            st.values = [M['KeyValue'](key=k, value=str(b[k])) for k in b]
            arr.status.append(st)
            s.pub_diag.publish(arr)

    rclpy.init()
    n = TerrainProprioception()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    try:
        rclpy.try_shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):    # a second SIGINT while shutting down
        pass


if __name__ == '__main__':
    main()
