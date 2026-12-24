#!/usr/bin/env python3
"""Passage exit while reversing (25 Dec, R6_live_lean_rep3 reverse leg, x 21.23 -> 20.98): the policy lost the map
(no_map) / the walls beside the body, the width target went home 250 -> 476 mm with the trailing end still between the
passage-2 walls (x 21.0 .. 22.2, 560 mm) and the wheels wedged on the wall for 182 s.
Fix: gap_memory (the confirmed passage w_max on an odom grid applies while it lies under the footprint) and
blind_width (no map: never widen). Run: python3 test_passage_exit.py"""
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import reconfig_core as rc  # noqa: E402

DEMO = os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml')
X0, X1, GAP = 21.0, 22.2, 0.56


def policy(**kw):
    P = {}
    if os.path.exists(DEMO):
        y = yaml.safe_load(open(DEMO))
        P = {k: v for k, v in y['reconfig_policy']['ros__parameters'].items() if k in rc.DEFAULTS}
    P.update(kw)
    return rc.Policy(P)


def bins_at(x, heading, P, walls=True):
    """flat-ground bins along the travel direction; gap_m where the bin centre is between the passage walls."""
    out = []
    c = math.cos(heading)
    for k in range(-7, 50):
        u = k * P['bin'] + P['bin'] / 2
        xb = x + u * c
        d = dict(u=round(u, 3), n=20, ground=0.0, side_deg=0.0, grade_deg=0.0, step_m=0.0, rough_m=0.0, protrude_m=0.0,
                 gap_m=GAP if (walls and X0 <= xb <= X1) else float('inf'))
        if math.isfinite(d['gap_m']):
            d['gap_centre'] = 0.0
        out.append(d)
    return out


def state(pol, x, heading, w, t, wt):
    pol.P['travel_body'] = math.atan2(math.sin(heading), math.cos(heading))
    return dict(w=w, h=0.0, w_target=wt, h_target=0.0, t=t, pose=(x, 0.0, 0.0), heading=heading, pose_odom=(x, 0.0, 0.0),
                heading_odom=heading, margin=35.0, v=0.3)


def drive(pol, xs, heading, t0, walls=True, map_ok=lambda x: True):
    w, t, log = rc.W_MAX * 0 + 0.0, t0, []
    wt = w
    for x in xs:
        st = state(pol, x, heading, w, t, wt)
        b = bins_at(x, heading, pol.P, walls) if map_ok(x) else None
        o = pol.decide(b, st)
        wt = w = o['width']          # actuator follows instantly (worst case for the wedge)
        log.append((round(x, 2), round(w, 3), o['reasons']))
        t += 0.1
    return log, t


def test_reverse_exit_keeps_narrow_until_trailing_end_is_out():
    pol = policy()
    along = pol.P['half_length']
    wpass = (GAP - 2 * pol.P['gap_clearance'] - 2 * pol.P['half_body_home']) / 2
    fwd = [18.0 + 0.03 * i for i in range(int((23.5 - 18.0) / 0.03))]
    log, t = drive(pol, fwd, 0.0, 0.0)
    inside = [w for x, w, _ in log if X0 - along <= x <= X1 + along]
    assert max(inside) <= wpass + 1e-6, max(inside)
    # reverse leg; the map is lost at x 21.5 .. 21.1 (R6: no_map) and the walls are not in the bins near the exit
    rev = [23.5 - 0.03 * i for i in range(int((23.5 - 19.5) / 0.03))]
    log, _ = drive(pol, rev, math.pi, t + 50.0, map_ok=lambda x: not (21.1 <= x <= 21.5))
    for x, w, why in log:
        if x - along < X1 and x + along > X0:            # footprint overlaps the passage
            assert w <= wpass + 1e-6, (x, w, why)
    out = [w for x, w, _ in log if x + along < X0 - 0.2]
    assert out and min(out) > wpass + 0.05, 'width must return home once the trailing end is out'
    print('PASS test_reverse_exit_keeps_narrow_until_trailing_end_is_out',
          f'(w_pass {wpass:.3f}; first home x {next(x for x, w, _ in log if x < X0 and w > wpass + 0.05)})')


def test_old_behaviour_reproduced_without_memory():
    pol = policy(gap_mem=False)
    along = pol.P['half_length']
    wpass = (GAP - 2 * pol.P['gap_clearance'] - 2 * pol.P['half_body_home']) / 2
    log, t = drive(pol, [18.0 + 0.03 * i for i in range(184)], 0.0, 0.0)
    # no map, bins without the walls next to the body (self-filter zone): blind_width alone still holds while blind ...
    log, _ = drive(pol, [21.6 - 0.03 * i for i in range(30)], math.pi, t + 50, walls=False,
                   map_ok=lambda x: x < 21.25)
    bad = [(x, w) for x, w, _ in log if x - along < X1 and x + along > X0 and w > wpass + 1e-6]
    assert bad, 'without gap_memory the width widens inside the passage once the map returns without the walls'
    print('PASS test_old_behaviour_reproduced_without_memory', f'(widened at x {bad[0][0]} to {bad[0][1]:.3f})')


def test_blind_width_never_widens_without_a_map():
    pol = policy(gap_mem=False)
    st = state(pol, 5.0, 0.0, -0.1, 10.0, -0.1)
    o = pol.decide(None, st)
    assert o['width'] <= -0.1 + 1e-9 and 'blind_width' in o['reasons'], o
    print('PASS test_blind_width_never_widens_without_a_map')


if __name__ == '__main__':
    test_reverse_exit_keeps_narrow_until_trailing_end_is_out()
    test_old_behaviour_reproduced_without_memory()
    test_blind_width_never_widens_without_a_map()


def test_gap_in_vegetation_is_not_remembered():
    pol = policy()
    st = state(pol, 9.0, 0.0, 0.0, 10.0, 0.0)
    R = [dict(u=0.4, kind='gap', val=0.5, w_max=-0.09), dict(u=0.3, kind='vegetation', val=0.12, v_cap=0.15)]
    pol.gap_memory(R, st)
    st2 = state(pol, 9.4, math.pi, 0.0, 30.0, 0.0)          # reversing back over the spot
    assert pol.gap_memory([], st2) == [], 'a gap read in grass must not be stored'
    pol.gap_memory([dict(u=0.4, kind='gap', val=0.5, w_max=-0.09)], state(pol, 9.0, 0.0, 0.0, 40.0, 0.0))
    assert pol.gap_memory([], state(pol, 9.4, math.pi, 0.0, 50.0, 0.0)), 'a solid passage is still stored'
    print('PASS test_gap_in_vegetation_is_not_remembered')


if __name__ == '__main__':
    test_gap_in_vegetation_is_not_remembered()
