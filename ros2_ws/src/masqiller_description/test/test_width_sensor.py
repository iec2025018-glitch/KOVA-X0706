"""Offline tests of the width sensor model and cross-check, with injected faults. python3 -m pytest -q <this file>"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import width_sensor_core as wc  # noqa: E402

DT = 0.01


def run(secs, q_cmd, fault='none', slip=0.0, chk=None, model=None, t0=0.0, fault_at=1.0):
    """q_cmd(t) = step-count position per arm; the real arms are q + slip after fault_at."""
    chk = chk or wc.Checker()
    model = model or wc.SensorModel()
    out = []
    for i in range(int(secs / DT)):
        t = t0 + i * DT
        q = q_cmd(t)
        chk.set_steps(q, q, t)
        real = q + (slip if t - t0 >= fault_at else 0.0)
        ratio = model.read(wc.true_extension(real, real), fault if t - t0 >= fault_at else 'none')
        out.append((t, chk.sample(ratio, t), 0.476 + 2 * real))
    return chk, out


def still(t):
    return 0.0


def sweep(t):
    return max(-0.12, min(0.108, -0.12 + 0.045 * t))


def test_accuracy_over_full_stroke():
    for seed in range(20):
        chk, out = run(6.0, sweep, model=wc.SensorModel(seed=seed))
        assert chk.fault is None
        errs = [abs(w - true) for _, w, true in out if w is not None]
        assert len(errs) > 550 and max(errs) < 0.002


def test_range_ends():
    for q, width in ((-0.12, 0.236), (0.108, 0.692)):
        chk, out = run(0.5, lambda t: q)
        assert chk.fault is None and abs(out[-1][1] - width) < 0.002


@pytest.mark.parametrize('kw,why', [
    (dict(fault='broken_wire'), 'out_of_range'),
    (dict(fault='offset'), 'jump'),
    (dict(slip=0.02), 'jump'),                                  # sudden belt skip
])
def test_sudden_faults_latch_at_once(kw, why):
    chk, out = run(3.0, still, **kw)
    assert chk.fault == why
    assert all(w is None for t, w, _ in out if t >= 1.0)


def test_slow_belt_slip_is_caught():
    chk, model = wc.Checker(), wc.SensorModel()
    out = []
    for i in range(600):
        t = i * DT
        chk.set_steps(0.0, 0.0, t)
        real = 0.002 * max(0.0, t - 1.0)                        # arms creep 2 mm/s, step count unchanged
        out.append((chk.sample(model.read(wc.true_extension(real, real)), t), 0.476 + 2 * real))
    assert chk.fault == 'disagrees_with_step_count'
    assert all(abs(w - true) < 0.002 for w, true in out if w is not None)


def test_stuck_reading_caught_when_width_moves():
    chk, out = run(5.0, sweep, fault='stuck')
    assert chk.fault == 'disagrees_with_step_count'
    assert all(abs(w - true) < 0.008 for _, w, true in out if w is not None)


def test_stuck_reading_while_still_is_not_detectable():
    chk, out = run(3.0, still, fault='stuck')                   # known limit: the true width has not changed
    assert chk.fault is None and abs(out[-1][1] - 0.476) < 0.002


def test_stale_sensor_and_no_step_count():
    chk, _ = run(1.0, still)
    assert chk.tick(1.1) is None and chk.tick(2.0) == 'stale_sensor'
    fresh = wc.Checker()
    assert fresh.sample(0.532, 0.0) is None and fresh.fault is None


def test_wrong_saved_position_at_power_up():
    chk, model = wc.Checker(), wc.SensorModel()
    for i in range(100):
        chk.set_steps(0.0, 0.0, i * DT)                         # firmware assumes home
        assert chk.sample(model.read(wc.true_extension(0.05, 0.05)), i * DT) is None
    assert chk.fault == 'disagrees_with_step_count'


def test_hold_and_reset():
    chk, _ = run(2.0, lambda t: 0.04, fault='broken_wire')
    assert abs(chk.hold_command() - 0.04) < 1e-9
    assert chk.sample(0.5, 3.0) is None                         # latched
    chk.reset()
    assert chk.fault is None
