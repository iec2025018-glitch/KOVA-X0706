#!/usr/bin/env python3
"""Offline closed-loop simulator of ONE masqiller wheel: brushed DC gear motor + gearbox + wheel + vehicle share,
H-bridge driver (VNH5019 primary, L298N comparison), 3S LiPo, quadrature encoder, speed estimator and the firmware PI (+ feed-forward, anti-windup).
Pure Python/numpy; no ROS, no Gazebo.

Plant (same equations as ~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py; constants from its
motor_model.yaml through motor_constants(), copied below because motor_model.py imports rclpy):
  Ko = Kt N (output-side back-EMF / torque constant), R = R_motor + R_driver, te = L/R (electrical lag)
  driver      V_term = duty * max(V_batt - V_d0, 0) - R_drv * i   sign-magnitude PWM, brake-to-GND (slow decay)
              in the off phase, so the average voltage is linear in duty  (= motor_model's "V - drop, R + R_drv")
              VNH5019: V_d0 0, R_drv 0.05 ohm;  L298N: V_d0 1.9 V, R_drv 0.65 ohm
  electrical  te di/dt = (V_term - R_motor i - Ko w) / (R_motor + R_drv) ... written as i_ss = (duty V_av - Ko w)/R
  gearbox     tau_out = Ko i * eta   while the motor drives the wheel (power motor -> wheel, and at rest)
              tau_out = Ko i / eta   while the wheel back-drives the motor (braking; motor_model: i = I0 + tau eta/Ko)
  friction    Coulomb tau_c = Ko eta I0 (motor no-load current) + rolling resistance, stiction 1.2 tau_c (Karnopp)
              friction='tanh' reproduces motor_model's smooth I0 tanh(w/0.5) instead (less conservative)
  inertia     J = m r^2 / 4 + J_wheel + J_rotor N^2   (motor_model's J_tot)
  battery     V_batt = OCV - r_pack * (4 |duty i| + I_electronics)        (r0 + r1 of motor_model.yaml battery)
Encoder: 11 PPR Hall, x4 -> 44 N counts per wheel rev, with a realistic uneven edge pattern (A duty 46 %, B phase
  75 deg, B duty 53 %); edges are timestamped by interpolation inside the plant step.
Speed estimators (what the firmware can compute):
  M        counts per loop period / T
  MA       counts over a sliding window of max(T, 20 ms)
  MT_tick  Teensy/hardware counter read every loop tick: time between the ticks at which the count changed, over
           >= 4 counts (one full quadrature cycle, cancels the uneven edges) and >= 5 T; decays as 1 count / age
           when no edge arrives. Timestamps quantised to the loop tick. (default: what teensy/wheel_pi does)
  MT_isr   the same with exact edge timestamps (pin-change ISR / input capture)
"""
import math
import os
from collections import deque

import yaml

HOME = os.path.expanduser('~')
CFG = f'{HOME}/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml'
KGCM = 0.0980665
RPM = 2 * math.pi / 60


def motor_constants(v):
    """COPY of motor_model.motor_constants (that module imports rclpy). Variant dict -> (N, R, Kt, I0, eta, v_nom)."""
    N = float(v['ratio']); vn = float(v.get('v_nom', 12.0)); i0 = float(v.get('no_load_current_a', 0.08))
    if 'resistance_ohm' in v:
        R = float(v['resistance_ohm']); kt = float(v['kt_nm_per_a']); eta = float(v.get('efficiency', 0.6))
    else:
        R = vn / float(v['stall_current_a'])
        w0 = float(v['no_load_rpm']) * RPM
        kt = (vn - i0 * R) / (w0 * N)
        if 'efficiency_override' in v:
            eta = float(v['efficiency_override'])
        else:
            eta = float(v['stall_torque_kgcm']) * KGCM / (kt * N * (float(v['stall_current_a']) - i0))
    return N, R, kt, i0, min(max(eta, 0.05), 1.0), vn


_cfg = None


def cfg():
    global _cfg
    if _cfg is None:
        with open(CFG) as f: _cfg = yaml.safe_load(f)
    return _cfg


DRIVERS = {
    # Pololu Dual VNH5019 (PRIMARY since 11 Dec 2026): MOSFET bridge, ~0.05 ohm in the path (hot), no fixed drop,
    # 12 A continuous; current-sense output 0.14 V/A of the HIGH-SIDE MOSFET current -> Teensy ADC.
    'vnh5019': dict(v_d0=0.0, r_drv=0.05, i_lim=12.0, sense=True),
    # L298N (comparison): bipolar stage, drop 1.9 V + 0.65 ohm * I, 2 A/channel, sense pins unused
    'l298n': dict(v_d0=1.9, r_drv=0.65, i_lim=2.0, sense=False),
}
try:   # take the numbers from motor_model.yaml `drivers:` when present
    for _k, _d in (yaml.safe_load(open(CFG)).get('drivers') or {}).items():
        if _k in DRIVERS:
            DRIVERS[_k].update(v_d0=float(_d.get('driver_drop_v', DRIVERS[_k]['v_d0'])),
                               r_drv=float(_d.get('driver_resistance_ohm', DRIVERS[_k]['r_drv'])),
                               i_lim=float(_d.get('current_limit_a', DRIVERS[_k]['i_lim'])))
except Exception:
    pass
# VNH5019 current sense into the Teensy 4.1 ADC: 0.14 V/A, 12-bit over 3.3 V -> 5.76 mA/LSB, +-20 mA noise;
# the CS pin mirrors the high-side MOSFET current only: averaged by the board RC it reads |d| * |i| while the
# bridge drives (i in the drive direction) and ~0 while the motor regenerates through the low side.
CS_V_PER_A = 0.14
ADC_LSB_A = 3.3 / 4096 / CS_V_PER_A
CS_NOISE_A = 0.020


def motor_params(variant, driver='vnh5019', mass=None, scale=None):
    """Plant parameter dict for a motor_model.yaml variant. scale: dict of multipliers (R, Kt, eta, Jrot)."""
    c = cfg()['motor_model']; var = cfg()['variants'][variant]
    N, Rm, kt, I0, eta, vn = motor_constants(var)
    if mass is None and variant.startswith('gm37_555'):
        mass = 16.31   # robot with the 555 motors + electronics (the 520 variants keep the yaml 14.96)
    s = dict(R=1.0, Kt=1.0, eta=1.0, Jrot=1.0)
    if scale: s.update(scale)
    Rm *= s['R']; kt *= s['Kt']; eta = min(eta * s['eta'], 1.0)
    r = c.get('wheel_radius', 0.04); m = c.get('vehicle_mass_kg', 14.96) if mass is None else mass
    Jw = c.get('wheel_inertia', 1.45e-4)
    Jrot = float(var.get('rotor_inertia', c.get('rotor_inertia', 1.5e-6))) * N * N * s['Jrot']
    d = DRIVERS[driver]
    b = cfg()['battery']
    return dict(variant=variant, driver=driver, N=N, Rm=Rm, Rd=d['r_drv'], R=Rm + d['r_drv'], Ko=kt * N, I0=I0,
                eta=eta, Vd0=d['v_d0'], ilim=d['i_lim'], sense=d['sense'], te=c.get('electrical_time_constant_s', 0.002),
                J=m * r * r / 4 + Jw + Jrot, Jveh=m * r * r / 4, Jrot=Jrot, Jw=Jw, r=r, m=m,
                r_pack=b.get('r0_ohm', 0.06) + b.get('r1_ohm', 0.03), i_elec=c.get('electronics_w', 12.0) / 11.1,
                cpr=44.0 * N)


def linear_plant(p, V_batt=11.1, branch='motor'):
    """First-order small-signal plant from the terminal voltage command u [V] to wheel speed: (K [rad/s/V], tau [s])."""
    g = p['eta'] if branch == 'motor' else 1.0 / p['eta']
    return 1.0 / p['Ko'], p['J'] * p['R'] / (g * p['Ko'] ** 2)


def capability(p, V_batt, tau_load, w=None):
    """Steady capability through the driver: max wheel speed under tau_load, and max torque at speed w."""
    Vav = max(V_batt - p['Vd0'], 0.0); Ko, R, eta = p['Ko'], p['R'], p['eta']
    i_need = p['I0'] + tau_load / (Ko * eta)
    i_need = min(i_need, p['ilim'])
    w_max = (Vav - i_need * R) / Ko
    out = dict(w_max=w_max, tau_stall=Ko * eta * (min(Vav / R, p['ilim']) - p['I0']), w0=(Vav - p['I0'] * R) / Ko)
    if w is not None:
        out['tau_at_w'] = Ko * eta * (min((Vav - Ko * w) / R, p['ilim']) - p['I0'])
    return out


# ------------------------------------------------------------------------------------------------ encoder
class Encoder:
    """x4 quadrature count as a function of wheel angle, uneven Hall edge pattern, exact edge times."""
    EDGES = (0.0, 0.833, 1.84, 2.953)   # positions of the 4 edges inside one 4-count cycle (ideal 0, 1, 2, 3)

    def __init__(self, cpr):
        self.k = cpr / (2 * math.pi)     # counts per rad (ideal spacing)
        self.edges = deque(maxlen=64)    # (t, count)

    def count_at(self, pos):
        cyc = math.floor(pos / 4.0); f = pos - 4.0 * cyc
        n = 0
        for e in self.EDGES:
            if f >= e: n += 1
        return 4 * cyc + n

    def update(self, t0, th0, t1, th1):
        p0 = th0 * self.k; p1 = th1 * self.k
        c0 = self.count_at(p0); c1 = self.count_at(p1)
        if c1 != c0:
            step = 1 if c1 > c0 else -1
            for c in range(c0 + step, c1 + step, step):
                # position of the edge that produced count c (moving up) / left count c+1 (moving down)
                cc = c if step > 0 else c + 1
                cyc = math.floor((cc - 1) / 4); idx = (cc - 1) - 4 * cyc
                pe = 4.0 * cyc + self.EDGES[idx]
                fr = (pe - p0) / (p1 - p0) if p1 != p0 else 1.0
                self.edges.append((t0 + min(max(fr, 0.0), 1.0) * (t1 - t0), c))
        return c1


class SpeedEstimator:
    """Wheel speed from the x4 count. M / MA: count differences. MT_*: M/T method over the recorded edge times,
    window = a whole number of quadrature cycles (multiple of 4 counts: cancels the uneven Hall edges), >= min_counts
    and >= min_span seconds;
    edge times are known to the quantum q:
      MT_tick  q = loop period   (hardware counter read once per control tick)
      MT_fast  q = 100 us        (hardware counter polled by a 10 kHz timer, ~0.5 % CPU on a Teensy 4.1), window >= 8 ms
      MT_isr   q = 0             (pin-change ISR / input capture with a cycle-counter timestamp)
    When no edge arrives the estimate decays as 1.25 counts / age (and is 0 after max_age)."""
    QUANT = {'MT_tick': None, 'MT_fast': 1e-4, 'MT_isr': 0.0}

    def __init__(self, mode, T, cpr, min_counts=4, min_span=None, max_age=0.25):
        self.mode = mode; self.T = T; self.kc = 2 * math.pi / cpr
        self.prev_c = None; self.hist = deque(maxlen=max(2, int(round(max(T, 0.02) / T)) + 1))
        self.q = self.QUANT.get(mode, 0.0)
        if self.q is None: self.q = T
        if min_span is None:
            # windows short enough for a small delay, long enough that the timestamp quantum is <~1 % of the window
            min_span = {'MT_tick': max(4 * T, 0.01), 'MT_fast': 0.008, 'MT_isr': 0.002}.get(mode, 0.0)
        self.min_counts = min_counts; self.min_span = min_span; self.max_age = max_age
        self.rec = deque(maxlen=256); self._last_raw = -1.0
        self.w = 0.0

    def _mt(self, t_now):
        recs = self.rec
        if not recs:
            return 0.0
        t_last, c_last = recs[-1]
        age = t_now - t_last
        if age > self.max_age:
            return 0.0
        ref = None; oldest = None
        for (tr, cr) in reversed(recs):
            if t_last - tr > self.max_age: break
            if tr < t_last: oldest = (tr, cr)
            dc = abs(c_last - cr)
            if dc >= self.min_counts and dc % 4 == 0 and t_last - tr >= self.min_span:   # whole Hall cycles
                ref = (tr, cr); break
        if ref is None: ref = oldest
        if ref is None:
            return 0.0
        w = (c_last - ref[1]) * self.kc / (t_last - ref[0])
        if w != 0.0 and age > 0:
            bound = 1.25 * self.kc / age      # 1.25: the widest uneven Hall gap is ~1.11 counts
            if abs(w) > bound: w = math.copysign(bound, w)
        return w

    def update(self, t, count, enc_edges):
        if self.prev_c is None:
            self.prev_c = count; self.hist.append(count); self.rec.append((t, count))
            if enc_edges: self._last_raw = enc_edges[-1][0]
            return 0.0
        m = self.mode
        if m == 'M':
            self.w = (count - self.prev_c) * self.kc / self.T
        elif m == 'MA':
            self.hist.append(count)
            self.w = (self.hist[-1] - self.hist[0]) * self.kc / (self.T * (len(self.hist) - 1))
        else:
            # new edges since the last tick (enc_edges is a bounded deque: take the ones newer than the last record)
            q = self.q
            new = [e for e in enc_edges if e[0] > self._last_raw]
            for (te, c) in new:
                tq = math.ceil(te / q - 1e-9) * q if q > 0 else te
                tq = min(tq, t)
                self.rec.append((tq, c))
            if new: self._last_raw = new[-1][0]
            self.w = self._mt(t)
        self.prev_c = count
        return self.w

    def delay(self, w):
        """Approximate measurement delay [s] at wheel speed w (for the linear loop analysis)."""
        cps = max(abs(w) / self.kc, 1e-6)
        if self.mode == 'M': return self.T / 2
        if self.mode == 'MA': return max(self.T, 0.02) / 2
        win = max(self.min_counts / cps, self.min_span)
        win = math.ceil(win * cps / 4.0 - 1e-9) * 4.0 / cps          # whole Hall cycles
        return win / 2 + min(0.5 / cps, self.T) + self.q / 2


# ------------------------------------------------------------------------------------------------ controller
class WheelPI:
    """Python mirror of teensy/wheel_pi (float). Output u in volts at the motor, duty = u / V_available.
    gains: Kp [V/(rad/s)], Ki [V/rad], b setpoint weight; ff: back-EMF + R*I_ff (friction + acceleration).
    aw: 'clamp' (conditional integration) | 'backcalc' (tracking time Tt) | 'none'.
    brake_scale: multiply the PI action by this while the motor brakes (estimated from u, w and the model);
    1 = off. dob_gain: current-sensed load-torque compensation (needs a current-sensing driver).
    Kp_lo / Ki_lo: low-speed gain set (|ref| < w_blend[0]); (Kp, Ki) apply above w_blend[1]; linear blend between.
    The integrator is in volts, so the blend is bumpless; keep b = 1 (a P term on b*ref with b < 1 makes the
    braking-branch gain switch bump)."""

    def __init__(self, T, model, Kp, Ki, b=1.0, aw='clamp', Tt=None, vcomp=True, V_nom=11.1, ff=True,
                 ff_accel=True, tau_roll_ff=0.03, pwm_bits=12, brake_scale=1.0, dob_gain=0.0, dob_tau=0.02,
                 Kd=0.0, d_tau=0.005, Kp_lo=None, Ki_lo=None, w_blend=(1.875, 2.5)):
        self.T = T; self.m = model; self.Kp = Kp; self.Ki = Ki; self.b = b; self.aw = aw
        # speed schedule: (Kp_lo, Ki_lo) below w_blend[0], (Kp, Ki) above w_blend[1] rad/s of |ref|, linear between
        self.Kp_hi, self.Ki_hi = Kp, Ki
        self.Kp_lo = Kp if Kp_lo is None else Kp_lo; self.Ki_lo = Ki if Ki_lo is None else Ki_lo
        self.w_blend = w_blend
        self.Tt = Tt if Tt else (max(Kp / Ki, T) if Ki > 0 else 1.0)
        self.vcomp = vcomp; self.V_nom = V_nom; self.ff = ff; self.ff_accel = ff_accel; self.tau_roll = tau_roll_ff
        self.q = (1 << pwm_bits) - 1; self.brake_scale = brake_scale
        self.dob_gain = dob_gain; self.dob_tau = dob_tau; self.Kd = Kd; self.d_tau = d_tau
        self.I = 0.0; self.u = 0.0; self.duty = 0.0; self.tau_hat = 0.0; self.w_prev = None; self.dterm = 0.0
        self.tau_model = 0.0

    def i_for_torque(self, tau, w):
        m = self.m
        return tau / (m['Ko'] * m['eta']) if tau * w >= 0 else tau * m['eta'] / m['Ko']

    def update(self, w_ref, a_ref, w_meas, v_batt, i_meas=None):
        m = self.m; T = self.T
        s = 1.0 if w_ref > 1e-3 else (-1.0 if w_ref < -1e-3 else 0.0)
        u_ff = 0.0
        if self.ff:
            tau_ff = s * self.tau_roll + (m['J'] * a_ref if self.ff_accel else 0.0)
            i_ff = m['I0'] * s + self.i_for_torque(tau_ff, w_ref)
            u_ff = m['Ko'] * w_ref + m['R'] * i_ff
        v_av = max((v_batt if self.vcomp else self.V_nom) - m['Vd0'], 1.0)
        # load-torque observer (current sensing): tau_load = tau_motor - J dw/dt, low-passed
        if self.w_prev is None: self.w_prev = w_meas
        acc = (w_meas - self.w_prev) / T
        # model-based current (duty, V_batt, speed): what a driver without current sense can estimate
        i_mod = (self.duty * max(v_batt - m['Vd0'], 0.0) - m['Ko'] * w_meas) / m['R']
        tmod = m['Ko'] * i_mod * (m['eta'] if i_mod * w_meas >= 0 else 1.0 / m['eta'])
        self.tau_model += T / (self.dob_tau + T) * (tmod - m['J'] * acc - self.tau_model)
        if i_meas is not None:
            # load-torque observer from the current sense. The VNH5019 CS only sees the high-side (driving)
            # current: while the model says the motor brakes (current against the drive), use the model current
            i_use = i_meas if i_mod * self.duty > 0 else i_mod
            tm = m['Ko'] * i_use * (m['eta'] if i_use * w_meas >= 0 else 1.0 / m['eta'])
            a = T / (self.dob_tau + T)
            self.tau_hat += a * (tm - m['J'] * acc - self.tau_hat)
        if self.dob_gain > 0 and i_meas is not None and s != 0.0:
            # only loads that OPPOSE the commanded motion (uphill, kerb, soft ground); assisting loads (downhill)
            # put the motor in the back-driven branch where the CS is blind and the 1/eta jump made it chatter
            extra = max(s * self.tau_hat - self.tau_roll, 0.0)
            u_ff += self.dob_gain * m['R'] * s * extra / (m['Ko'] * m['eta'])
        e = w_ref - w_meas
        x = min(1.0, max(0.0, (abs(w_ref) - self.w_blend[0]) / (self.w_blend[1] - self.w_blend[0])))
        self.Kp = self.Kp_lo + x * (self.Kp_hi - self.Kp_lo); self.Ki = self.Ki_lo + x * (self.Ki_hi - self.Ki_lo)
        # braking-branch gain schedule: the model current sign vs the speed sign
        g = 1.0
        if self.brake_scale != 1.0:
            i_est = (self.u - m['Ko'] * w_meas) / m['R']
            if i_est * w_meas < 0 and abs(w_meas) > 0.2: g = self.brake_scale
        up = g * self.Kp * (self.b * w_ref - w_meas)
        if self.Kd > 0:
            a = T / (self.d_tau + T)
            self.dterm += a * (-g * self.Kd * acc - self.dterm)
        u = u_ff + up + self.I + self.dterm
        duty = u / v_av
        ds = min(1.0, max(-1.0, duty))
        if self.aw == 'backcalc':
            self.I += T * (g * self.Ki * e + (ds - duty) * v_av / self.Tt)
        elif self.aw == 'clamp':
            if not ((duty > 1.0 and e > 0) or (duty < -1.0 and e < 0)):
                self.I += T * g * self.Ki * e
        else:
            self.I += T * g * self.Ki * e
        ds = round(ds * self.q) / self.q
        self.u = ds * v_av; self.duty = ds; self.w_prev = w_meas
        return ds


# ------------------------------------------------------------------------------------------------ plant
class Plant:
    def __init__(self, p, friction='coulomb', tau_roll=0.03, ws=0.1):
        self.p = p; self.friction = friction; self.tau_roll = tau_roll; self.ws = ws
        self.w = 0.0; self.i = 0.0; self.th = 0.0; self.vb = 12.0

    def step(self, dt, duty, ocv, tau_ext):
        p = self.p
        self.vb = ocv - p['r_pack'] * (4 * abs(duty * self.i) + p['i_elec'])
        vav = max(self.vb - p['Vd0'], 0.0)
        i_ss = (duty * vav - p['Ko'] * self.w) / p['R']
        self.i = i_ss + (self.i - i_ss) * math.exp(-dt / p['te'])
        self.i = max(-p['ilim'], min(p['ilim'], self.i))
        tin = p['Ko'] * self.i
        sv = (1.0 if tin >= 0 else -1.0) * self.w
        f = min(1.0, max(0.0, (sv + 2 * self.ws) / self.ws))     # 1 = motor drives the wheel, 0 = wheel back-drives
        eta = p['eta']
        tout = tin * (f * eta + (1 - f) / eta)
        tc = p['Ko'] * eta * p['I0'] + self.tau_roll
        drive = tout - tau_ext
        J = p['J']; w = self.w
        if self.friction == 'tanh':
            w = w + dt / J * (drive - tc * math.tanh(w / 0.5))
        elif abs(w) < 1e-6:
            if abs(drive) > 1.2 * tc:
                w = dt / J * (drive - math.copysign(tc, drive))
            else:
                w = 0.0
        else:
            wn = w + dt / J * (drive - math.copysign(tc, w))
            w = 0.0 if wn * w < 0 else wn
        th0 = self.th
        self.th += 0.5 * (self.w + w) * dt
        self.w = w
        return th0, self.th


# ------------------------------------------------------------------------------------------------ scenario runner
def slew(prev, target, rate, T):
    d = target - prev
    return prev + max(-rate * T, min(rate * T, d))


def run(p, ctrl_kw, f_loop=200.0, est='MT_tick', est_kw=None, duration=5.0, ref=lambda t: 0.0, load=lambda t, w: 0.0,
        ocv=lambda t: 11.7, cmd_rate=100.0, slew_rate=18.75, use_slew=True, plant_hz=None, friction='coulomb',
        tau_roll=0.03, ctrl_model=None, i_noise=0.01, seed=1, w0=None, log_every=1):
    """Closed loop. ref(t): wheel speed command [rad/s] as sent by the ROS side (sampled at cmd_rate, held);
    firmware slews it at slew_rate (rad/s^2) and uses the slew as acceleration FF. load(t, w): external torque
    [N m, + opposes forward]. ctrl_model: the parameter dict the firmware believes (default = nominal plant).
    Returns dict of lists (t, w, w_meas, ref, duty, i, vb, tau_hat, tau_model)."""
    import random
    rnd = random.Random(seed)
    T = 1.0 / f_loop
    if plant_hz is None: plant_hz = max(1000.0, 4.0 * f_loop)
    nsub = max(1, int(round(plant_hz / f_loop))); dt = T / nsub
    pl = Plant(p, friction=friction, tau_roll=tau_roll)
    cm = ctrl_model or p
    ctrl = WheelPI(T, cm, **ctrl_kw)
    enc = Encoder(p['cpr']); es = SpeedEstimator(est, T, p['cpr'], **(est_kw or {}))
    if w0:
        pl.w = w0; es.w = w0
        ctrl.I = 0.0
    t = 0.0; ref_held = 0.0; next_cmd = 0.0; r_s = w0 or 0.0; a_f = 0.0
    vmeas = ocv(0.0); imeas = 0.0
    L = dict(t=[], w=[], w_meas=[], ref=[], ref_s=[], duty=[], i=[], vb=[], tau_hat=[], tau_model=[], load=[])
    count = enc.count_at(pl.th * enc.k)
    n = int(round(duration * f_loop))
    edges_view = enc.edges
    for k in range(n):
        if t >= next_cmd - 1e-12:
            ref_held = ref(t); next_cmd += 1.0 / cmd_rate
        r_prev = r_s
        r_s = slew(r_s, ref_held, slew_rate, T) if use_slew else ref_held
        # acceleration FF from the slewed reference, low-passed over ~2 command periods (the 100 Hz command
        # staircase makes the raw slew rate alternate between the limit and 0)
        a_f += T / (2.0 / cmd_rate + T) * ((r_s - r_prev) / T - a_f)
        a_ref = a_f
        wm = es.update(t, count, edges_view)
        vmeas += T / (0.02 + T) * (pl.vb - vmeas)
        if p['sense']:
            # CS = |d| |i| (drive direction only), noise, ADC quantisation; firmware divides by |d| (min 0.05)
            cs = imeas + rnd.gauss(0, CS_NOISE_A)
            cs = max(0.0, round(cs / ADC_LSB_A) * ADC_LSB_A)
            im = math.copysign(cs / max(abs(ctrl.duty), 0.05), ctrl.duty) if ctrl.duty != 0 else 0.0
        else:
            im = None
        duty = ctrl.update(r_s, a_ref, wm, vmeas, im)
        if k % log_every == 0:
            L['t'].append(t); L['w'].append(pl.w); L['w_meas'].append(wm); L['ref'].append(ref_held)
            L['ref_s'].append(r_s); L['duty'].append(duty); L['i'].append(pl.i); L['vb'].append(pl.vb)
            L['tau_hat'].append(ctrl.tau_hat); L['tau_model'].append(ctrl.tau_model)
        for j in range(nsub):
            tl = load(t, pl.w)
            th0, th1 = pl.step(dt, duty, ocv(t), tl)
            count = enc.update(t, th0, t + dt, th1)
            hs = abs(duty * pl.i) if duty * pl.i > 0 else 0.0     # high-side current, averaged
            imeas += dt / (0.001 + dt) * (hs - imeas)
            t += dt
        if k % log_every == 0:
            L['load'].append(load(t, pl.w))
    return L
