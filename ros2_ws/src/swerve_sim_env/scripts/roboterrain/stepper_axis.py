#!/usr/bin/env python3
"""Stepper axis with an absolute magnetic encoder: the board-side logic, the stepper plant and the AS5600 model.

Pure Python, no ROS. Used by stepper_model.py (sim). AxisController is a line-by-line mirror of the Teensy module
masqiller_hardware/firmware/teensy_drive/lib/masq_steer_enc/src/stepper_encoder.{h,cpp}; keep the two in step: the
C++ host test (teensy_drive/test/host_steer_enc, `make`) replays vectors generated from this file (gen_vectors.py)
and requires bit-identical outputs.

AxisController (one steering or lift axis on the board)
  counter      step counter of the step generator (microsteps; what FastAccelStepper calls getCurrentPosition)
  emitted      STEP pulses actually sent (counter minus every re-sync); the plant only sees these
  update(dt, target, raw, valid):
    1. homing (closed loop): HOME_SAMPLES consecutive valid encoder reads within HOME_TOL of their mean
       -> counter := mean (absolute; no motion, no limit switch). Lift (multi-turn): the turn count comes from the
       position saved at power-down (self-locking T8x2 screw: it cannot move unpowered), the encoder supplies the
       angle within the turn.
    2. outer loop: err = encoder - counter/cpu
         |err| > loss_threshold  -> STEP LOSS: flag, count, counter := encoder (re-sync), slow the axis to
                                    slow_factor * max_vel for slow_hold_s
         |err| > deadband        -> counter += (err - deadband) * min(1, corr_gain dt)   (slow trim, no steps sent;
                                    accumulated below one microstep so it also works at a 500 Hz loop)
    3. step generator: trapezoidal move of the counter towards target at max_vel (x slow_factor), max_acc;
       every whole microstep moved is a STEP pulse (emitted).
  position reported to the host: the encoder (closed loop) or counter / cpu (open loop / encoder fault).
"""
import math

ENC_COUNTS = 4096
F_HOMED, F_HOMING, F_LOSS, F_ENC_FAULT, F_CLOSED = 1, 2, 4, 8, 16


def wrap_counts(d):
    """Signed difference of two 12-bit readings, -2048 .. 2047."""
    return ((int(d) + 2048) % ENC_COUNTS) - 2048


class AxisConfig:
    def __init__(self, **k):
        self.counts_per_unit = float(k.get('counts_per_unit', 200 * 16 * 3 / (2 * math.pi)))
        self.units_per_enc_rev = float(k.get('units_per_enc_rev', 2 * math.pi))   # steer 2 pi, lift = screw lead
        self.enc_sign = int(k.get('enc_sign', 1))
        self.enc_zero = int(k.get('enc_zero', 0))          # raw reading at joint zero (assembly calibration)
        self.multiturn = bool(k.get('multiturn', False))
        self.min_pos = float(k.get('min_pos', -1.5446))
        self.max_pos = float(k.get('max_pos', 1.5446))
        self.max_vel = float(k.get('max_vel', 3.0))
        self.max_acc = float(k.get('max_acc', 30.0))
        self.deadband = float(k.get('deadband', math.radians(0.5)))
        self.corr_gain = float(k.get('corr_gain', 5.0))
        self.loss_threshold = float(k.get('loss_threshold', math.radians(1.8)))
        self.slow_factor = float(k.get('slow_factor', 0.5))
        self.slow_hold_s = float(k.get('slow_hold_s', 2.0))
        self.home_samples = int(k.get('home_samples', 5))
        self.home_tol = float(k.get('home_tol', math.radians(0.5)))
        self.enc_fail_limit = int(k.get('enc_fail_limit', 3))
        self.closed_loop = bool(k.get('closed_loop', True))


class AxisController:
    def __init__(self, cfg, saved_pos=0.0):
        self.c = cfg
        self.counter = 0          # microsteps
        self.emitted = 0          # STEP pulses sent (signed sum)
        self.frac = 0.0           # sub-microstep remainder of the generator
        self.vel = 0.0            # generator speed, units/s
        self.flags = 0
        self.fail = 0
        self.slow_t = 0.0
        self.loss_events = 0
        self.lost_counts = 0      # sum of the re-sync corrections at loss events (signed microsteps)
        self.trim_counts = 0      # sum of the small outer-loop trims (signed microsteps)
        self.trim_acc = 0.0       # sub-microstep remainder of the trims (small trims at 500 Hz are << 1 count)
        self.enc_pos = None       # decoded encoder position, units
        self.saved_pos = saved_pos
        self._home = []
        self._last_raw = None
        self._acc = 0
        if not cfg.closed_loop:
            self.flags = F_HOMED  # open loop: homed by a switch (or assumed) before this object is used

    # ---------------------------------------------------------------- encoder decoding
    def _decode(self, raw):
        c = self.c
        u = c.units_per_enc_rev / ENC_COUNTS
        if not c.multiturn:
            return c.enc_sign * wrap_counts(raw - c.enc_zero) * u
        self._acc += wrap_counts(raw - self._last_raw)      # needs < half a turn between two reads
        self._last_raw = raw
        return c.enc_sign * (self._acc - c.enc_zero) * u

    def _seed_multiturn(self, raw):
        """Pick the turn so the decoded position is nearest the position saved at power-down."""
        c = self.c
        u = c.units_per_enc_rev / ENC_COUNTS
        want = self.saved_pos / (c.enc_sign * u) + c.enc_zero      # accumulated counts at saved_pos
        k = int(round((want - raw) / ENC_COUNTS))
        self._acc = raw + k * ENC_COUNTS
        self._last_raw = raw

    def set_counter_units(self, pos):
        self.counter = int(round(pos * self.c.counts_per_unit))
        self.frac = 0.0

    def position(self):
        """Position reported to the host (units)."""
        if (self.flags & F_CLOSED) and self.enc_pos is not None:
            return self.enc_pos
        return self.counter / self.c.counts_per_unit

    # ---------------------------------------------------------------- one control cycle
    def update(self, dt, target, raw, valid):
        c = self.c
        if self.slow_t <= 0:
            self.flags &= ~F_LOSS
        if c.closed_loop:
            if valid:
                if c.multiturn and self._last_raw is None:
                    self._seed_multiturn(raw)
                self.enc_pos = self._decode(raw)
                self.fail = 0
                self.flags &= ~F_ENC_FAULT
            else:
                self.fail += 1
                if self.fail >= c.enc_fail_limit:
                    self.flags |= F_ENC_FAULT
        if not (self.flags & F_HOMED):
            self.flags |= F_HOMING
            if valid and self.enc_pos is not None:
                self._home.append(self.enc_pos)
                self._home = self._home[-c.home_samples:]
                m = sum(self._home) / len(self._home)
                if len(self._home) == c.home_samples and all(abs(h - m) <= c.home_tol for h in self._home):
                    self.set_counter_units(m)
                    self.flags = (self.flags | F_HOMED) & ~F_HOMING
            return 0                                          # no steps until homed
        closed = c.closed_loop and not (self.flags & F_ENC_FAULT) and self.enc_pos is not None
        self.flags = (self.flags | F_CLOSED) if closed else (self.flags & ~F_CLOSED)
        if closed and valid:
            err = self.enc_pos - self.counter / c.counts_per_unit
            if abs(err) > c.loss_threshold:
                corr = int(round(self.enc_pos * c.counts_per_unit)) - self.counter
                self.lost_counts += corr
                self.loss_events += 1
                self.set_counter_units(self.enc_pos)
                self.trim_acc = 0.0
                self.vel = 0.0                                # the rotor stalled: restart the ramp from rest
                self.slow_t = c.slow_hold_s
                self.flags |= F_LOSS
            elif abs(err) > c.deadband:
                self.trim_acc += (err - math.copysign(c.deadband, err)) * min(1.0, c.corr_gain * dt) * c.counts_per_unit
                n = int(round(self.trim_acc))
                self.trim_acc -= n
                self.counter += n
                self.trim_counts += n
        # ---- step generator (trapezoidal, the counter moves, every whole microstep is a STEP pulse)
        vmax = c.max_vel * (c.slow_factor if self.slow_t > 0 else 1.0)
        self.slow_t = max(0.0, self.slow_t - dt)
        tgt = min(c.max_pos, max(c.min_pos, target))
        d = tgt - (self.counter + self.frac) / c.counts_per_unit
        v_des = math.copysign(min(vmax, math.sqrt(2.0 * c.max_acc * abs(d))), d) if abs(d) > 0.5 / c.counts_per_unit else 0.0
        dv = c.max_acc * dt
        self.vel = max(self.vel - dv, min(self.vel + dv, v_des))
        inc = self.vel * dt * c.counts_per_unit + self.frac
        if v_des == 0.0 and abs(self.vel) <= dv:
            self.vel = 0.0
            inc = float(int(round(tgt * c.counts_per_unit)) - self.counter)   # snap the last fraction
        n = int(round(inc))
        self.frac = inc - n if v_des != 0.0 else 0.0
        self.counter += n
        self.emitted += n
        return n


# ==================================================================== plant (sim only)
class StepperPlant:
    """A hybrid stepper (50 rotor teeth) through a reduction, driven by a chopper with microstepping.

    true position = initial + (emitted + lost) / counts_per_unit + elastic load angle
    Per cycle: available torque = pull-out torque at the step rate x run-current scale (moving) or holding torque x
    hold-current scale (standstill). Required = |joint load| x load_to_motor + rotor inertia x acceleration.
    Required > available -> the rotor slips by whole electrical periods (4 full steps): while moving it stalls
    (loses at least the steps commanded this cycle), at standstill the load back-drives it one period per cycle.
    """

    def __init__(self, cpu, microsteps, curve_sps, curve_nm, hold_nm, run_scale, hold_scale, load_to_motor,
                 rotor_inertia, initial=0.0, lag=True, refractory_s=0.03, stop_lo=None, stop_hi=None):
        self.cpu = cpu
        self.ms = microsteps
        self.period = 4 * microsteps
        self.cs, self.cn = list(curve_sps), list(curve_nm)
        self.hold = hold_nm
        self.run_scale, self.hold_scale = run_scale, hold_scale
        self.k = load_to_motor
        self.J = rotor_inertia
        self.initial = initial
        self.lag_on = lag
        self.refr = refractory_s
        self.prev_emit = 0
        self.v_prev = 0.0
        self.lost = 0
        self.lag = 0.0
        self.slip_events = 0
        self.t_since_move = 1.0
        self.t_refr = 0.0
        self.margin = 1.0          # available / required (last cycle)
        self.tau_req = 0.0
        self.tau_av = 0.0
        # mechanical end stops (joint units; None = none). At a stop the rotor stalls: commanded counts past it are
        # lost steps (11 Dec: without this the open-loop steer plant ran to 258 deg against a +-90 deg joint)
        self.stop_lo, self.stop_hi = stop_lo, stop_hi
        self.stop_hits = 0

    def pullout(self, sps):
        xs, ys = self.cs, self.cn
        if sps <= xs[0]:
            return ys[0]
        for i in range(1, len(xs)):
            if sps <= xs[i]:
                f = (sps - xs[i - 1]) / (xs[i] - xs[i - 1])
                return ys[i - 1] + f * (ys[i] - ys[i - 1])
        return ys[-1]

    def step(self, dt, emitted, load):
        """load: torque (force) the actuator has to apply on the joint, joint units (N m or N), signed."""
        d = emitted - self.prev_emit
        self.prev_emit = emitted
        sps = abs(d) / dt / self.ms                       # full steps per second
        self.t_since_move = 0.0 if d else self.t_since_move + dt
        moving = self.t_since_move < 0.05
        rad_per_count = 2 * math.pi / (200 * self.ms)     # motor shaft
        w = d / dt * rad_per_count
        alpha = (w - self.v_prev) / dt
        self.v_prev = w
        tau_load = load * self.k
        self.tau_req = abs(tau_load + self.J * alpha)
        self.tau_av = self.pullout(sps) * self.run_scale if moving else self.hold * self.hold_scale
        self.margin = self.tau_av / max(self.tau_req, 1e-9)
        self.t_refr = max(0.0, self.t_refr - dt)
        if self.tau_req > self.tau_av and self.t_refr <= 0.0:
            s = -1 if (tau_load + self.J * alpha) > 0 else 1       # the load pushes the rotor back
            n = max(1, int(math.ceil(abs(d) / self.period))) if (moving and d * s < 0) else 1
            self.lost += s * n * self.period
            self.slip_events += 1
            self.t_refr = self.refr
        if self.lag_on:
            x = min(self.tau_req / max(self.tau_av, 1e-9), 1.0)
            lag_motor = math.asin(x) / 50.0                          # 50 rotor teeth: tau = tau_max sin(50 theta)
            sgn = -1 if (tau_load + self.J * alpha) > 0 else 1
            self.lag = sgn * lag_motor / rad_per_count / self.cpu   # in joint units
        p = self.initial + (emitted + self.lost) / self.cpu
        for lim, past in ((self.stop_hi, lambda v, l: v > l), (self.stop_lo, lambda v, l: v < l)):
            if lim is not None and past(p, lim):
                self.lost -= (p - lim) * self.cpu          # the stalled rotor stays at the stop
                self.stop_hits += 1
                p = lim
        return self.position(emitted)

    def position(self, emitted=None):
        e = self.prev_emit if emitted is None else emitted
        p = self.initial + (e + self.lost) / self.cpu + self.lag
        if self.stop_hi is not None:
            p = min(p, self.stop_hi)
        if self.stop_lo is not None:
            p = max(p, self.stop_lo)
        return p


# ==================================================================== AS5600 model (sim only)
class AS5600Model:
    """12-bit magnetic angle sensor on a shaft: magnet mounting offset, eccentricity (1st/2nd harmonic), Gaussian
    noise, 12-bit quantisation, sample-and-hold at the I2C read rate with one read of latency."""

    def __init__(self, rng, units_per_rev, sign=1, offset_counts=0.0, ecc1_deg=0.0, ecc2_deg=0.0,
                 noise_deg=0.0, rate_hz=500.0, dropout=0.0):
        self.rng = rng
        self.u = units_per_rev
        self.sign = sign
        self.off = offset_counts
        self.e1 = math.radians(ecc1_deg)
        self.e2 = math.radians(ecc2_deg)
        self.ph1, self.ph2 = rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi)
        self.noise = math.radians(noise_deg)
        self.period = 1.0 / rate_hz
        self.drop = dropout
        self.t = 0.0
        self.held = None

    def read(self, dt, pos):
        """pos: true joint position (units). Returns (raw 0..4095, valid)."""
        self.t += dt
        if self.held is None or self.t >= self.period:
            self.t = self.t % self.period if self.held is not None else 0.0
            a = 2 * math.pi * pos / self.u * self.sign
            a += self.e1 * math.sin(a + self.ph1) + self.e2 * math.sin(2 * a + self.ph2)
            a += self.rng.gauss(0.0, self.noise) if self.noise > 0 else 0.0
            raw = int(round(a / (2 * math.pi) * ENC_COUNTS + self.off)) % ENC_COUNTS
            valid = not (self.drop > 0 and self.rng.random() < self.drop)
            self.held = (raw, valid)
        return self.held
