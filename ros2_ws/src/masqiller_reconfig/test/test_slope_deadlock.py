#!/usr/bin/env python3
"""Deadlock on the 20 deg side slope (24 Dec, R1_live_lean lap 2, reconf_trace.csv t 213-275, x 15.89): speed cap 0,
branch navigate, flags tip_limited, roll 14 deg, lean 0/69/0/80 mm, width 676 mm (target 676), margin 37 deg.
Cause: measured width 0.0998 vs the roll requirement W_MAX 0.108 -> 'wait_roll' (v 0), while reconfig_policy's target
hysteresis kept the target at 0.100 (0.108 - 0.100 = 0.0079999 < hysteresis_w 0.008): the widening was never commanded.
Run: python3 test_slope_deadlock.py"""
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import reconfig_core as rc  # noqa: E402

DEMO = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml')


def policy(**kw):
    P = {}
    if os.path.exists(DEMO):                       # the R1 run's parameters (v_side_lean 0.35 ...)
        y = yaml.safe_load(open(DEMO))
        P = {k: v for k, v in y['reconfig_policy']['ros__parameters'].items() if k in rc.DEFAULTS}
    P.update(kw)
    return rc.Policy(P)


def node_hold(w, w0, P):
    """reconfig_policy's target hysteresis (abs(w - w0) < hysteresis_w keeps the old target)."""
    return w0 if abs(w - w0) < P['hysteresis_w'] else w


def state(wm, wt, t, x=15.888, margin=37.0):
    l = [0.0, 0.069, 0.0, 0.080]
    hy = rc.DEFAULTS['half_track_home'] + wm
    return dict(w=wm, h=0.0, v=0.0, roll_deg=14.0, pitch_deg=1.0, lift_pitch_deg=0.0, lift_spread=0.08,
                lift_roll_deg=math.degrees(math.atan((l[0] + l[2] - l[1] - l[3]) / 2 / (2 * hy))), margin=margin, t=t,
                w_target=wt, h_target=0.0, pose=(x, 0.007, 0.0), pose_odom=(x, 0.007, 0.0), heading=0.0)


def test_no_wait_for_a_width_the_node_never_commands():
    pol = policy()
    out = pol.decide([], state(0.0998, 0.100, 230.0))
    assert out['width'] == 0.108, out
    assert node_hold(out['width'], 0.100, pol.P) == 0.100          # the node keeps 0.100 (the R1 situation)
    assert out['speed_limit'] > 0.0 and 'wait_roll' not in out['caps'], out


def test_actuator_lag_still_waits_but_crawls_at_a_healthy_margin():
    pol = policy()
    out = pol.decide([], state(0.060, 0.108, 230.0))                # target commanded, arms still 48 mm short
    assert 'wait_roll' in out['caps'] and out['speed_limit'] == pol.P['tip_crawl_v'], out
    out = pol.decide([], state(0.060, 0.108, 231.0, margin=12.0))   # low margin: stop and widen first (as before)
    assert out['speed_limit'] == 0.0, out


def test_zero_cap_watchdog_flags_config_stalled():
    pol = policy(tip_crawl_margin_deg=90.0)                         # force the old 0 cap (actuator stalled short)
    seen = []
    for k in range(30):
        out = pol.decide([], state(0.060, 0.108, 230.0 + 0.5 * k))
        seen.append('config_stalled' in out['flags'])
        assert out['speed_limit'] == 0.0
    assert not any(seen[:20]) and all(seen[-8:]), seen               # after zero_cap_s (10 s), not before
    out = pol.decide([], state(0.060, 0.108, 245.5, x=15.95))      # moved 6 cm: the timer restarts
    assert 'config_stalled' not in out['flags'], out


if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'):
            f()
            print('PASS', n)
