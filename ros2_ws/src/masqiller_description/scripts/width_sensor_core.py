#!/usr/bin/env python3
"""Draw-wire width sensor: geometry, sim error model and the cross-check. Pure Python (no ROS), so it is tested offline.

Geometry (URDF): anchors on the two arms, base_link x -0.190, z 0.160; the sensor body sits on the left arm.
  arm separation D = 0.336 + qL + qR        (qL, qR = width joints, -0.120 .. +0.108 m)
  wire extension   = D - 0.070              (body 45 mm + hook 25 mm) -> 0.026 .. 0.482 m of a 0.500 m sensor
  track width      = 0.476 + qL + qR        = extension + 0.210  -> 0.236 .. 0.692 m
A broken wire retracts to 0 and a broken electrical lead is pulled down to 0: both are outside the valid range.

Error model (sensor class: 500 mm potentiometer draw-wire, e.g. Micro-Epsilon WPS-500-MK30 P25, catalogue
cat--wireSENSOR--en.pdf): linearity +-0.25 % FSO = +-1.25 mm, resolution 0.3 mm. ASSUMED (not from a datasheet):
0.15 mm rms electrical noise, two-point calibration at install (no offset / gain error).
"""
import math
import random

RANGE_M = 0.500
EXT_AT_ZERO = 0.266          # extension at qL = qR = 0
TRACK_MINUS_EXT = 0.210
EXT_MIN, EXT_MAX = 0.026, 0.482
LINEARITY_M = 0.00125
RESOLUTION_M = 0.0003
NOISE_M = 0.00015            # assumption


def true_extension(q_left, q_right):
    return EXT_AT_ZERO + q_left + q_right


class SensorModel:
    """True extension -> output ratio 0..1. fault: none | broken_wire | stuck | offset (+20 mm)."""

    def __init__(self, seed=1, noise_m=NOISE_M):
        self.rng = random.Random(seed)
        self.phase = self.rng.uniform(0.0, 2.0 * math.pi)     # this unit's linearity curve
        self.noise_m = noise_m
        self.last = 0.0

    def read(self, ext, fault='none'):
        if fault == 'broken_wire':
            return 0.0
        if fault == 'stuck':
            return self.last
        v = ext + LINEARITY_M * math.sin(2.0 * math.pi * ext / RANGE_M + self.phase) + self.rng.gauss(0.0, self.noise_m)
        if fault == 'offset':
            v += 0.020
        v = round(v / RESOLUTION_M) * RESOLUTION_M
        self.last = max(0.0, min(1.0, v / RANGE_M))
        return self.last


class Checker:
    """Accepts a reading only if fresh, in range, physically possible and in agreement with the step count.
    Any failure after start-up LATCHES: nothing is published as valid until reset()."""

    def __init__(self, range_margin=0.008, max_speed=0.10, jump_margin=0.004, tol=0.005, tol_time=0.30,
                 stale=0.25, settle=5):
        self.range_margin, self.max_speed, self.jump_margin = range_margin, max_speed, jump_margin
        self.tol, self.tol_time, self.stale, self.settle = tol, tol_time, stale, settle
        self.reset()

    def reset(self):
        self.fault = None
        self.good = 0
        self.ext = self.t_sensor = self.steps = self.t_steps = self.t_disagree = None
        self.last_valid = None               # track width (m) of the last accepted reading

    def set_steps(self, q_left, q_right, t):
        if math.isfinite(q_left) and math.isfinite(q_right):
            self.steps, self.t_steps = true_extension(q_left, q_right), t

    def _latch(self, why):
        self.fault = why
        return None

    def sample(self, ratio, t):
        """-> measured track width (m) or None (not valid; see .fault)."""
        if self.fault:
            return None
        if not math.isfinite(ratio):
            return self._latch('not_a_number')
        ext = ratio * RANGE_M
        prev, t_prev = self.ext, self.t_sensor
        self.ext, self.t_sensor = ext, t
        if not EXT_MIN - self.range_margin <= ext <= EXT_MAX + self.range_margin:
            return self._latch('out_of_range')
        if prev is not None:
            if t - t_prev > self.stale:
                return self._latch('stale_sensor')
            if abs(ext - prev) > self.max_speed * max(0.0, t - t_prev) + self.jump_margin:
                return self._latch('jump')
        if self.t_steps is None:
            return None                      # no step count yet: not valid, not a fault
        if t - self.t_steps > self.stale:
            return self._latch('stale_step_count')
        if abs(ext - self.steps) > self.tol:
            self.good = 0
            if self.t_disagree is None:
                self.t_disagree = t
            if t - self.t_disagree >= self.tol_time:
                return self._latch('disagrees_with_step_count')
            return None
        self.t_disagree = None
        self.good += 1
        if self.good < self.settle:
            return None
        self.last_valid = ext + TRACK_MINUS_EXT
        return self.last_valid

    def tick(self, t):
        """Call on a timer: catches a sensor or step count that has gone silent."""
        if not self.fault and self.t_sensor is not None and t - self.t_sensor > self.stale:
            self.fault = 'stale_sensor'
        return self.fault

    def hold_command(self):
        """Width offset (per arm, m) to hold on a fault: where the step count says the motor is now."""
        return None if self.steps is None else 0.5 * (self.steps - EXT_AT_ZERO)
