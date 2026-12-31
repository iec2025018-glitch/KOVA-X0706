"""Chassis feedback logic (opt-in): width correction, leg height check, stuck diagnosis. Pure Python, no ROS.

Units: width = per-arm offset in m (track = 0.476 + 2 w), lift in m, steer in rad, wheel in rad/s.
"""
import math
import random

W_MIN, W_MAX = -0.120, 0.108
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')

# Leg height sensor: a 100 mm slide potentiometer between each arm and its lift carriage.
# Both numbers are ASSUMED class values, NOT from a datasheet.
LEG_LINEARITY_M = 0.0005
LEG_NOISE_M = 0.0002


class LegSensorModel:
    """True lift -> measured lift. fault: none | broken | stuck | offset (+15 mm)."""

    def __init__(self, seed=1):
        self.rng = random.Random(seed)
        self.phase = [self.rng.uniform(0.0, 2.0 * math.pi) for _ in LEGS]
        self.last = [0.0] * 4

    def read(self, i, q, fault='none'):
        if fault == 'broken':
            return float('nan')
        if fault == 'stuck':
            return self.last[i]
        v = q + LEG_LINEARITY_M * math.sin(60.0 * q + self.phase[i]) + self.rng.gauss(0.0, LEG_NOISE_M)
        if fault == 'offset':
            v += 0.015
        self.last[i] = v
        return v


def leg_disagrees(measured, joint, tol=0.004):
    return not math.isfinite(measured) or abs(measured - joint) > tol


class Watch:
    """'stuck' = further than tol from the target and not moving for window seconds."""

    def __init__(self, tol, min_progress, window):
        self.tol, self.min_progress, self.window = tol, min_progress, window
        self.ref = self.t_ref = None

    def update(self, target, meas, t):
        if abs(target - meas) <= self.tol:
            self.ref = None
            return False
        if self.ref is None or abs(meas - self.ref) >= self.min_progress:
            self.ref, self.t_ref = meas, t
            return False
        return t - self.t_ref >= self.window


class WidthController:
    """target + measured (sensor) + joint (stands for the step count) -> command for the driver.

    blocked (joint not where commanded, not moving) -> hold, back off, retry; max_tries then latched fault.
    slip (joint where commanded, sensor elsewhere) -> trim the command; max_tries then latched fault.
    """

    def __init__(self, tol=0.004, window=1.5, hold_s=1.0, backoff=0.010, backoff_s=1.0, max_tries=3,
                 max_trim=0.030, settle_s=0.6):
        self.tol, self.hold_s, self.backoff, self.backoff_s = tol, hold_s, backoff, backoff_s
        self.max_tries, self.max_trim, self.settle_s = max_tries, max_trim, settle_s
        self.watch = Watch(tol, 0.0015, window)
        self.reset()

    def reset(self):
        self.target = self.cmd = None
        self.state, self.t_state = 'OK', 0.0
        self.tries = self.corrections = 0
        self.trim = 0.0
        self.t_still = self.still_ref = None
        self.hold_at = self.back_at = None
        self.watch.ref = None
        self.reason = ''

    def set_target(self, w):
        w = min(max(w, W_MIN), W_MAX)
        if self.state == 'FAULT':
            return
        if self.target is None or abs(w - self.target) > 0.005:
            self.tries = self.corrections = 0
            self.trim = 0.0
            self.state = 'OK'
            self.watch.ref = None
        self.target = w

    def fault(self, reason, at):
        if self.state != 'FAULT':
            self.state, self.reason, self.hold_at = 'FAULT', reason, at

    @property
    def stop_rover(self):
        return self.state != 'OK'

    def step(self, meas, joint, t):
        """-> command (w) or None (nothing to send yet). meas None = no valid reading this tick."""
        if self.state == 'FAULT':
            self.cmd = self.hold_at if self.hold_at is not None else joint
            return self.cmd
        if self.target is None or meas is None:
            return self.cmd
        if self.state == 'HOLD':
            if t - self.t_state >= self.hold_s:
                d = -self.backoff if self.target > self.back_at else self.backoff
                self.state, self.t_state = 'BACKOFF', t
                self.cmd = min(max(self.back_at + d, W_MIN), W_MAX)
            return self.cmd
        if self.state == 'BACKOFF':
            if t - self.t_state >= self.backoff_s:
                self.state, self.t_state = 'RETRY', t
                self.watch.ref = None
                self.cmd = min(max(self.target + self.trim, W_MIN), W_MAX)
            return self.cmd
        self.cmd = min(max(self.target + self.trim, W_MIN), W_MAX)
        if abs(meas - self.target) <= self.tol:
            self.state = 'OK'
            self.watch.ref = None
            self.still_ref = None
            return self.cmd
        if abs(joint - self.cmd) > self.tol:           # the motor itself has not arrived
            self.still_ref = None
            if self.watch.update(self.cmd, joint, t):
                self.tries += 1
                if self.tries > self.max_tries:
                    self.fault('blocked', meas)
                    self.cmd = meas
                else:
                    self.state, self.t_state, self.back_at, self.cmd = 'HOLD', t, meas, meas
            return self.cmd
        if self.still_ref is None or abs(meas - self.still_ref) > 0.001:     # motor there, wait for the arm to settle
            self.still_ref, self.t_still = meas, t
        elif t - self.t_still >= self.settle_s:
            self.corrections += 1
            trim = self.trim + (self.target - meas)
            if self.corrections > self.max_tries or abs(trim) > self.max_trim:
                self.fault('slip', meas)
                self.cmd = meas
            else:
                self.trim, self.still_ref = trim, None
                self.cmd = min(max(self.target + self.trim, W_MIN), W_MAX)
        return self.cmd


class StuckMonitor:
    """One joint: stuck -> retry period(s) -> after max_tries latched fault."""

    def __init__(self, tol, min_progress, window, retry_s=3.0, max_tries=3):
        self.watch = Watch(tol, min_progress, window)
        self.retry_s, self.max_tries = retry_s, max_tries
        self.reset()

    def reset(self):
        self.stuck = self.latched = False
        self.t_stuck = None
        self.tries = 0
        self.watch.ref = None

    def update(self, target, meas, t):
        if self.latched:
            return True
        if not self.stuck:
            if self.watch.update(target, meas, t):
                self.stuck, self.t_stuck, self.tries = True, t, 0
        elif abs(target - meas) <= self.watch.tol:
            self.reset()
        else:
            self.tries = int((t - self.t_stuck) / self.retry_s)
            self.latched = self.tries >= self.max_tries
        return self.stuck


class Acks:
    """The commander's decision per part. Default is hold; 'ignore' lets the rover drive on (the part is still
    reported and is never pushed harder). Commands: 'ignore <part>' | 'hold <part>' | 'reset'."""

    def __init__(self):
        self.ignored = set()

    def command(self, text, parts):
        """-> (accepted, part or 'reset')."""
        word, _, part = text.strip().partition(' ')
        part = part.strip()
        if word == 'reset' and not part:
            self.ignored.clear()
            return True, 'reset'
        if word in ('ignore', 'hold') and part in parts:
            (self.ignored.add if word == 'ignore' else self.ignored.discard)(part)
            return True, part
        return False, part

    def stop(self, holding):
        """True if any part that wants the rover held has not been ignored."""
        return any(p not in self.ignored for p in holding)


def report(part, state, target=None, meas=None, reason=''):
    """Human-readable message, commanded / measured values, proposed action and how to answer."""
    if part == 'width':
        tr = lambda w: 0.476 + 2.0 * w  # noqa: E731
        head = (f'cannot return to width {tr(target):.3f} m' if target is not None else 'width cannot be trusted')
        at = f' (now {tr(meas):.3f} m)' if meas is not None else ''
        why, act = {
            'blocked': ('the arms stopped moving: something is in the way or the motor has stalled',
                        'clear the obstruction or drive to open ground, then send /chassis/reset'),
            'slip': ('the motor reached its step count but the arms did not: belt slipping or skipped steps',
                     'check belt tension and pulley grub screw, then send /chassis/reset'),
            'sensor': ('the width sensor failed its checks',
                       'check the draw wire and its cable, then send /chassis/reset'),
        }.get(reason, ('the arms stopped short of the target', 'holding and retrying automatically'))
    else:
        kind = part.split()[-1]
        head = f'{part} is not reaching its command'
        at = f' (target {target:.3f}, now {meas:.3f})' if target is not None and meas is not None else ''
        why, act = {
            'lift': ('lead screw jammed, motor stalled or load too high',
                     'rover stopped; unload that corner and check the screw, then send /chassis/reset'),
            'steer': ('wheel wedged or steering motor torque too low',
                      'rover stopped; steer while rolling or move the wheel free, then send /chassis/reset'),
            'wheel': ('wheel blocked or motor stalled',
                      'rover held; proposed: back off a short way and raise that corner (not done automatically)'),
            'sensor': ('the leg height sensor disagrees with the step count',
                       'rover stopped; check the slide sensor and cable, then send /chassis/reset'),
        }[kind]
    return dict(part=part, state=state, commanded=target, measured=meas, why=why, action=act,
                message=f'{head}{at} because {why}',
                answer=f"/chassis/ack: 'ignore {part}' to drive on, 'hold {part}' (default), or 'reset'")
