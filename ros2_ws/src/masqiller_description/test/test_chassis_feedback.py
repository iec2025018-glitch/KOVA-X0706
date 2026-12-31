import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import chassis_feedback_core as cf  # noqa: E402


def run(ctrl, target, T=30.0, limit=None, slip=0.0, dt=0.1, speed=0.05):
    """Toy arm: joint follows the command at `speed`, stops at `limit`; sensor = joint - slip."""
    joint, t, log = 0.0, 0.0, []
    ctrl.set_target(target)
    while t < T:
        cmd = ctrl.step(joint - slip, joint, t)
        if cmd is not None:
            goal = cmd if limit is None else min(cmd, limit)
            joint += max(-speed * dt, min(speed * dt, goal - joint))
        t += dt
        log.append(ctrl.state)
    return joint, log


def test_reaches_target():
    c = cf.WidthController()
    j, log = run(c, 0.08)
    assert abs(j - 0.08) < 0.004 and set(log) == {'OK'} and not c.stop_rover


def test_blocked_retries_then_latches():
    c = cf.WidthController()
    j, log = run(c, 0.08, limit=0.04)
    assert c.state == 'FAULT' and c.reason == 'blocked' and c.stop_rover
    assert {'HOLD', 'BACKOFF', 'RETRY'} <= set(log) and c.tries == 4
    assert abs(c.cmd - 0.04) < 0.002            # holds where it is: stops pushing
    c.set_target(0.0)
    assert c.state == 'FAULT'                   # latched
    assert 'cannot return to width 0.636' in cf.report('width', c.state, c.target, 0.04, c.reason)['message']


def test_slip_is_corrected():
    c = cf.WidthController()
    j, _ = run(c, 0.05, slip=0.010)
    assert c.state == 'OK' and abs(j - 0.010 - 0.05) < 0.004 and abs(c.trim - 0.010) < 0.002


def test_large_slip_faults():
    c = cf.WidthController()
    run(c, 0.02, slip=0.050)
    assert c.state == 'FAULT' and c.reason == 'slip'


def test_leg_sensor():
    m = cf.LegSensorModel()
    assert max(abs(m.read(0, q / 1000) - q / 1000) for q in range(81)) < 0.0015
    assert cf.leg_disagrees(m.read(0, 0.04, 'offset'), 0.04)
    assert cf.leg_disagrees(m.read(0, 0.04, 'broken'), 0.04)
    m.read(1, 0.01)
    assert cf.leg_disagrees(m.read(1, 0.05, 'stuck'), 0.05)


def test_ack_defaults_to_hold():
    a = cf.Acks()
    parts = ['width', 'front_left wheel']
    assert a.stop(['width'])
    assert a.command('ignore width', parts)[0] and not a.stop(['width'])
    assert a.stop(['width', 'front_left wheel'])
    assert a.command('hold width', parts)[0] and a.stop(['width'])
    assert not a.command('ignore everything', parts)[0]
    a.command('ignore width', parts)
    a.command('reset', parts)
    assert a.stop(['width'])
    r = cf.report('front_left wheel', 'STUCK', 5.0, 0.1)
    assert r['commanded'] == 5.0 and r['measured'] == 0.1 and r['why'] and r['action'] and 'ignore' in r['answer']


def test_stuck_monitor():
    s = cf.StuckMonitor(0.004, 0.002, 1.5)
    assert not any(s.update(0.08, min(0.08, 0.012 * k / 10), k / 10) for k in range(100))     # moving lift
    s.reset()
    res = [s.update(0.08, 0.02, k / 10) for k in range(200)]
    assert not res[10] and res[20] and s.latched
    s.reset()
    for k in range(30):
        s.update(0.08, 0.02, k / 10)
    assert s.stuck and not s.update(0.08, 0.079, 3.1)                                        # clears on arrival
