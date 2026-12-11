"""Unit tests for swerve_sim_env/scripts/roboterrain/terramechanics.py.   Run:  python3 -m pytest -q test_terramechanics.py"""
import json
import math
import os
import sys
from dataclasses import replace

import numpy as np
import pytest

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm  # noqa: E402

WH = tm.Wheel()
W = tm.masqiller_load()
HERE = os.path.dirname(os.path.abspath(__file__))


def test_masqiller_load():
    # explicit extra_kg: the default follows MASQILLER_BATTERY once followup.patch makes it battery-aware
    assert tm.masqiller_load(0.42) == pytest.approx((14.96 + 0.42) * 9.80665 / 4)


def test_shear_limits():
    so = tm.SOILS['sandy_loam']
    sig = np.array([1e4])
    assert tm.shear(sig, np.array([0.0]), so)[0] == 0.0
    full = so.c + 1e4 * so.tan_phi
    assert tm.shear(sig, np.array([10.0]), so)[0] == pytest.approx(full, rel=1e-6)
    assert tm.shear(sig, np.array([-10.0]), so)[0] == pytest.approx(-full, rel=1e-6)
    assert tm.shear(sig, np.array([so.K]), so)[0] == pytest.approx(full * (1 - math.exp(-1)), rel=1e-6)


def test_pressure_forms():
    so = tm.SOILS['firm_sand']
    z = 0.01
    assert tm.pressure(z, so, WH) == pytest.approx((so.kc / WH.b + so.kphi) * z ** so.n)
    re = replace(so, form='reece', kc_r=10.0, kphi_r=500.0, c=1000.0, gamma=15000.0)
    assert tm.pressure(z, re, WH) == pytest.approx((1000 * 10 + 15000 * WH.b * 500) * (z / WH.b) ** so.n)


@pytest.mark.parametrize('soil', ['firm_sand', 'sandy_loam', 'clay', 'wet_clay'])
@pytest.mark.parametrize('s', [-0.3, 0.0, 0.2, 0.6, 0.9])
def test_load_balance(soil, s):
    q = tm.solve(W, s, tm.SOILS[soil], WH)
    if q.ok:
        assert q.W == pytest.approx(W, rel=5e-3)
        assert 0 < q.z < WH.r


def test_bekker_closed_form_limit():
    """No shear, peak stress at the bottom (c1 = c2 = 0): the integrated rolling sinkage approaches Bekker's
    small-angle formula when z << r (large wheel, stiff soil)."""
    so = replace(tm.SOILS['firm_sand'], c=0.0, phi_deg=1e-9, c1=0.0, c2=0.0, n1=0.0)
    wh = tm.Wheel(r=0.5, b=0.3)
    q = tm.solve(2000.0, 0.0, so, wh)
    z0 = tm.bekker_rolling_sinkage(2000.0, so, wh)
    assert q.z / wh.r < 0.05
    assert q.z == pytest.approx(z0, rel=0.06)
    # the compaction resistance then equals Bekker's Rc (DP = -Rc)
    assert -q.DP == pytest.approx(tm.bekker_compaction_resistance(q.z, so, wh), rel=0.08)


def test_static_sinkage_monotone_and_below_rolling():
    so = tm.SOILS['sandy_loam']
    zs = [tm.static_sinkage(w, so, WH) for w in (10, 20, 40, 60)]
    assert all(a < b for a, b in zip(zs, zs[1:]))
    # a wheel at rest is carried by both halves of the arc: it sinks less than a rolling wheel
    assert tm.static_sinkage(W, so, WH) < tm.solve(W, 0.0, replace(so, n1=0.0), WH).z


def test_dp_rises_with_slip_large_wheel():
    so = replace(tm.SOILS['firm_sand'], n1=0.0)
    wh = tm.Wheel(0.25, 0.15)
    dp = [tm.solve(400.0, s, so, wh).DP for s in (0.0, 0.1, 0.2, 0.4, 0.6)]
    assert all(a < b for a, b in zip(dp, dp[1:]))
    assert dp[0] < 0 < dp[-1]


@pytest.mark.parametrize('soil', list(tm.SOILS))
def test_power_balance(soil):
    """No energy creation: input power T omega >= output power DP v for a driven wheel (0 <= s < 1)."""
    for s in (0.0, 0.1, 0.3, 0.6, 0.9):
        q = tm.solve(W, s, tm.SOILS[soil], WH)
        omega = 1.0
        v = (1 - s) * omega * WH.r
        assert q.T * omega >= q.DP * v - 1e-9


def test_slip_sinkage_and_multipass_deepen():
    so = tm.SOILS['firm_sand']
    assert tm.solve(W, 0.6, so, WH).z > tm.solve(W, 0.0, so, WH).z
    assert tm.solve(W, 0.6, tm.scaled(so, 4.0), WH).z > tm.solve(W, 0.6, so, WH).z
    assert tm.scaled(replace(so, mp_alpha=0.0), 8.0) == replace(so, mp_alpha=0.0)


def test_table_interpolation_exact_at_nodes():
    so = tm.SOILS['clay']
    tab = tm.build_table(so, WH, loads=[20.0, 40.0], slips=[0.0, 0.3, 0.6], passes=[1.0, 2.0])
    q = tm.solve(40.0, 0.3, tm.scaled(so, 2.0), WH)
    assert tm.interp_table(tab, 'DP', 40.0, 0.3, 2.0) == pytest.approx(q.DP, rel=1e-9)
    mid = tm.interp_table(tab, 'DP', 30.0, 0.3, 1.0)
    lo, hi = tm.interp_table(tab, 'DP', 20.0, 0.3, 1.0), tm.interp_table(tab, 'DP', 40.0, 0.3, 1.0)
    assert mid == pytest.approx(0.5 * (lo + hi))


def test_grip_fit_reproduces_linear_curve():
    tab = dict(r=0.04, passes=np.array([1.0, 2.0]), loads=np.array([10.0, 50.0]), slips=np.linspace(0, 1, 11))
    tau = np.minimum(tab['slips'] / 2.0, 0.4)                   # c = 2, mu = 0.4
    tab['T'] = np.broadcast_to(tau * 0.04, (2, 2, 11)) * np.array([10.0, 50.0])[None, :, None]
    mu, c, e = tm.grip_fit(tab, 30.0)
    assert mu == pytest.approx(0.4, rel=0.03) and c == pytest.approx(2.0, rel=0.06) and e < 0.01


def test_validation_regression():
    """validate_model.py results: leave-one-wheel-out slip RMSE of the calibrated set stays < 0.2."""
    path = os.path.join(HERE, 'validation.json')
    if not os.path.exists(path):
        pytest.skip('run validate_model.py first')
    v = json.load(open(path))
    assert v['fits'][v['chosen_form']]['loo_rmse_all'] < 0.2
    so = tm.SOILS['loose_sand']
    cal = v['calibrated']
    assert so.phi_deg == pytest.approx(cal['phi_deg']) and so.K == pytest.approx(cal['K'])
    assert so.n == pytest.approx(cal['n']) and so.kphi == pytest.approx(cal['kphi'], rel=1e-3)
    assert so.form == cal['form']
    if cal['form'].startswith('mgs'):
        assert so.k_hat == pytest.approx(cal['k_hat'], rel=1e-4) and so.m_hat == pytest.approx(cal['m_hat'])
