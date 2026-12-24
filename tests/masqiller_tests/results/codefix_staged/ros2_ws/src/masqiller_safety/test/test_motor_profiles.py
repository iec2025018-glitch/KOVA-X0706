"""safety_core MOTOR_PROFILES (25 Dec codefix, risk suite m2): the GM37-555 channel limits let a legitimate slope hold
run while a stall still trips; the JGB37-520 profile equals the old defaults. The 555 numbers are ASSUMED (need a
555 bench test), see safety_core.py. Pure Python, no ROS:  python3 -m pytest test_motor_profiles.py"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from safety_core import DEFAULTS, MOTOR_PROFILES, I2t, SafetyCore, profile_for_variant  # noqa: E402

DT = 0.01
# 555 (GM37-555PM 1:19, motor_model.yaml datasheet form): Ko = Kt x N, eta, I0
KO, ETA, I0, ILIM = 0.4449, 0.516, 0.25, 6.5


def hold_current(mass_kg, deg):
    """per-wheel current to hold / climb steadily on `deg` (step() convention: I0 + tau / (Ko eta))"""
    return I0 + mass_kg / 4 * 9.81 * 0.04 * math.sin(math.radians(deg)) / (KO * ETA)


class Rig:
    def __init__(self, **cfg):
        self.c = SafetyCore(**cfg); self.t = 0.0; self.cur = [0.2] * 4

    def run(self, s):
        o = None
        for _ in range(int(round(s / DT))):
            self.t += DT
            self.c.on_cmd(self.t, 0.2, 0.0, 0.0)
            self.c.on_heartbeat(self.t, 0, [1] * 4)
            self.c.on_currents(self.t, self.cur)
            self.c.on_battery(self.t, 3 * 3.9, 2.0, 3)
            o = self.c.step(self.t)
        return o


def test_variant_mapping():
    assert profile_for_variant('gm37_555pm_12v_250rpm_enc') == 'gm37_555'
    assert profile_for_variant('gm37_555pm_12v_160rpm_enc') == 'gm37_555'
    assert profile_for_variant('jgb37_520_12v_330rpm') == 'jgb37_520'
    assert profile_for_variant('') is None and profile_for_variant('bench_fit') is None


def test_520_profile_is_the_old_defaults():
    for k, v in MOTOR_PROFILES['jgb37_520'].items():
        assert DEFAULTS[k] == v, k


def test_555_peak_at_or_above_the_firmware_limit():
    p = MOTOR_PROFILES['gm37_555']
    assert ILIM <= p['i_peak_a'] < 8.5                          # limiter governs; below the datasheet stall
    assert p['i_cont_a'] > hold_current(16.31, 25.0)            # 25 deg hold / climb at 16.31 kg (3.19 A)


def test_555_slope_hold_does_not_trip():
    """25 deg hold / climb at 16.31 kg for 5 min (I2t only: the thermal model is a separate, placeholder limit)"""
    i = hold_current(16.31, 25.0)
    m = I2t(dict(DEFAULTS, **MOTOR_PROFILES['gm37_555']))
    for _ in range(int(300 / DT)):
        assert not m.step(DT, i)
    assert m.e == 0.0
    m520 = I2t(dict(DEFAULTS, **MOTOR_PROFILES['jgb37_520']))  # the 520 limits trip the same hold (the finding)
    assert any(m520.step(DT, i) for _ in range(int(2.0 / DT)))


def test_555_stall_trips_and_rearms():
    p = MOTOR_PROFILES['gm37_555']
    for i_stall in (ILIM, 6.25):                                 # the limit; the motor model's locked-rotor value
        m = I2t(dict(DEFAULTS, **p)); t = 0.0
        while not m.step(DT, i_stall):
            t += DT
            assert t < 3.0
        expect = p['i2t_max'] / (i_stall ** 2 - p['i_cont_a'] ** 2)
        assert abs(t - expect) < 0.02, (t, expect)
        assert m.why.startswith('I2t')                           # not the peak trip
        e_trip, frac = m.e, DEFAULTS['i2t_rearm_frac']; t = 0.0
        while not m.clear():
            m.step(DT, 0.0); t += DT
        assert abs(t - (e_trip - frac * p['i2t_max']) / p['i_cont_a'] ** 2) < 0.03
        assert t < 1.5                                           # re-armable within ~1.2 s


def test_555_supervisor_hold_vs_stall():
    """SafetyCore with the 555 profile: 60 s of a 25 deg hold on all wheels -> no stop; one wheel at the limit -> latched"""
    r = Rig(**MOTOR_PROFILES['gm37_555'])
    r.cur = [hold_current(16.31, 25.0)] * 4
    o = r.run(60.0)
    assert 'overcurrent' not in o['latched'] and not o['hard_stop']
    r.cur = [ILIM] + [hold_current(16.31, 25.0)] * 3
    o = r.run(1.2)
    assert 'overcurrent' in o['latched'] and 'front_left' in o['latched']['overcurrent']
