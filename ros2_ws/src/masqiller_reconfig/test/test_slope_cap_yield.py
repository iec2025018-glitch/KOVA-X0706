#!/usr/bin/env python3
"""test_slope_cap_yield.py (change 40, 25 Dec): the side-slope 'lift to 0' cap yields to a belly-clearance lift within
slope_cap_yield_m (opt-in), only where the tip model still finds a width; default 0 = old behaviour.
Scene: 3.5 deg side-slope bins at u 0.0-0.4, rough rock bins (protrude 0.09 m) at u 0.8-1.1 (Y2b_meadow_v10 return leg).
Run: python3 test_slope_cap_yield.py   (MASQ_RC_DIR=<dir> tests a staged reconfig_core.py)."""
import os, sys
sys.path.insert(0, os.environ.get('MASQ_RC_DIR', os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts')))
import reconfig_core as rc  # noqa: E402


def bins(side=3.5):
    b = [dict(u=round(u, 2), n=20, side_deg=side, grade_deg=0.0) for u in (0.0, 0.1, 0.2, 0.3, 0.4)]
    b += [dict(u=round(u, 2), n=20, side_deg=0.0, grade_deg=0.0, protrude_m=0.09, rough_m=0.03) for u in (0.8, 0.9, 1.0, 1.1)]
    return b


def lift(P_over, side=3.5):
    pol = rc.Policy(P_over)
    out = pol.decide(bins(side), dict(w=0.0, h=0.0, v=0.15, margin=40.0, t=1.0))
    return out['height'], out['flags']


def main():
    ok = True
    h0, f0 = lift({})
    print(f'off (default): lift {h0*1000:.0f} mm flags {sorted(f0)}')
    ok &= h0 < 1e-6 and 'height_conflict' in f0          # old behaviour: slope cap wins, the rock waits
    h1, f1 = lift({'slope_cap_yield_m': 1.5})
    print(f'yield 1.5 m:   lift {h1*1000:.0f} mm flags {sorted(f1)}')
    ok &= h1 > 0.03 and 'height_conflict' not in f1      # the clearance lift is planned before the rocks
    h2, _ = lift({'slope_cap_yield_m': 0.5})
    print(f'yield 0.5 m:   lift {h2*1000:.0f} mm (rocks beyond reach -> no yield)')
    ok &= h2 < 1e-6
    h3, f3 = lift({'slope_cap_yield_m': 1.5}, side=40.0)  # steep side slope: tip model finds no width -> cap stays
    print(f'yield, 40 deg: lift {h3*1000:.0f} mm flags {sorted(f3)}')
    ok &= h3 < 1e-6
    # with the requirement memory on (pose / heading / t: remember() confirms over ticks): the yield must act on the
    # remembered list (Y2b_meadow_v11_yield: applied before remember() it never reached the plan)
    for yv, want in ((0.0, False), (1.5, True)):
        pol = rc.Policy({'slope_cap_yield_m': yv})
        for k in range(8):
            out = pol.decide(bins(), dict(w=0.0, h=0.0, v=0.15, margin=40.0, t=1.0 + 0.1 * k, pose=(0.0, 0.0), heading=0.0))
        print(f'memory on, yield {yv}: lift {out["height"]*1000:.0f} mm')
        ok &= (out['height'] > 0.03) == want
    assert rc.DEFAULTS['slope_cap_yield_m'] == 0.0
    print('ALL OK' if ok else 'FAIL'); sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
