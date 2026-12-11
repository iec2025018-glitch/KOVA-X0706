"""Unit tests for scripts/safety_core.py (no ROS needed):  python3 -m pytest test/  (or colcon test)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from safety_core import SafetyCore  # noqa: E402

DT = 0.01


class Rig:
    """100 Hz loop with fresh cmd / heartbeat / battery / currents unless switched off."""

    def __init__(self, **cfg):
        self.c = SafetyCore(**cfg)
        self.t = 0.0
        self.cmd = (0.3, 0.0, 0.0)
        self.send_cmd = self.hb = True
        self.v, self.i_pack, self.cur = 3 * 3.9, 2.0, [0.2] * 4
        self.status, self.flags = 0, [1] * 4

    def run(self, s):
        o = None
        for _ in range(int(round(s / DT))):
            self.t += DT
            if self.send_cmd:
                self.c.on_cmd(self.t, *self.cmd)
            if self.hb:
                self.c.on_heartbeat(self.t, self.status, self.flags)
                self.c.on_currents(self.t, self.cur)
                self.c.on_battery(self.t, self.v, self.i_pack, 3)
            o = self.c.step(self.t)
        return o


def first(r, pred, tmax):
    for _ in range(int(tmax / DT)):
        o = r.run(DT)
        if pred(o):
            return r.t, o
    return None, o


def test_ok_and_cmd_watchdog():
    r = Rig()
    o = r.run(1.0)
    assert o['state'] == 'OK' and not o['hard_stop'] and o['speed_scale'] == 1.0
    t_last = r.t
    r.send_cmd = False
    t, o = first(r, lambda o: o['hard_stop'], 1.0)
    assert o['state'] == 'IDLE'
    assert 0.25 < t - t_last <= 0.25 + 2 * DT
    r.send_cmd = True
    o = r.run(0.05)
    assert not o['hard_stop'] and o['state'] == 'OK'          # cmd watchdog clears by itself


def test_heartbeat_watchdog():
    r = Rig()
    r.run(0.5)
    t_last = r.t
    r.hb = False
    t, o = first(r, lambda o: o['hard_stop'], 1.0)
    assert 'heartbeat_stale' in o['reasons'] and o['state'] == 'STOPPED'
    assert 0.1 < t - t_last <= 0.1 + 2 * DT
    r.hb = True
    assert not r.run(0.05)['hard_stop']


def test_estop_latch_and_reset():
    r = Rig()
    r.run(0.5)
    r.c.estop(r.t, 'test')
    o = r.run(0.01)
    assert o['state'] == 'ESTOP' and o['hard_stop'] and o['estop']['latched']
    o = r.run(2.0)
    assert o['state'] == 'ESTOP'                                  # stays latched
    ok, msg = r.c.reset(r.t)
    assert not ok and 'zero' in msg                               # joystick still deflected
    r.cmd = (0.0, 0.0, 0.0)
    r.run(0.1)
    ok, _ = r.c.reset(r.t)
    assert ok
    assert r.run(0.02)['state'] == 'OK'


def test_board_estop_and_diag():
    r = Rig()
    r.cmd = (0.0, 0.0, 0.0)
    r.run(0.3)
    r.status = 0x01                                               # HW E-stop loop open
    o = r.run(0.02)
    assert o['state'] == 'ESTOP' and 'board' in o['estop']['source']
    r.run(1.0)
    ok, msg = r.c.reset(r.t)
    assert not ok and 'mushroom' in msg                           # still pressed
    r.status = 0
    r.run(0.1)
    assert not r.c.reset(r.t)[0]                                  # E-stop hold-off (0.5 s after the last request)
    r.run(0.5)
    assert r.c.reset(r.t)[0]
    r.flags[2] = 0x11                                             # VNH DIAG fault on rear_left
    o = r.run(0.02)
    assert o['state'] == 'FAULT' and 'board_fault' in o['latched'] and o['hard_stop']
    r.flags[2] = 0x01
    r.run(0.1)
    assert r.c.reset(r.t)[0]


def test_overcurrent_i2t():
    r = Rig()
    r.run(0.5)
    r.cur = [1.25, 0.2, 0.2, 0.2]                                 # front_left stalled against a wall
    t0 = r.t
    t, o = first(r, lambda o: 'overcurrent' in o['latched'], 5.0)
    expect = 2.0 / (1.25 ** 2 - 0.8 ** 2)
    assert abs((t - t0) - expect) < 0.03, (t - t0, expect)
    assert o['hard_stop'] and 'front_left' in o['latched']['overcurrent']
    r.cur = [0.0] * 4
    r.cmd = (0.0, 0.0, 0.0)
    r.run(0.2)
    assert not r.c.reset(r.t)[0]                                  # still too much I2t
    r.run(2.0)
    assert r.c.reset(r.t)[0]


def test_peak_current():
    r = Rig()
    r.run(0.2)
    r.cur = [0.2, 6.0, 0.2, 0.2]
    o = r.run(0.01)
    assert 'overcurrent' not in o['latched']
    o = r.run(0.02)
    assert 'overcurrent' in o['latched']


def test_battery_staged():
    r = Rig()
    r.cmd = (0.3, 0.0, 0.0)
    seen = {}
    # discharge 3.70 -> 3.20 V/cell (open circuit) over 60 s at 2.5 A, loaded = ocv - I R
    for k in range(6000):
        ocv = 3.70 - 0.5 * k / 6000
        r.v = 3 * ocv - 2.5 * 0.09
        o = r.run(DT)
        for st in ('WARN', 'LIMITED', 'FAULT'):
            if o['state'] == st and st not in seen:
                seen[st] = (r.v / 3, o['speed_scale'], o['hard_stop'])
    # fast ramp (8 mV/s): the 2 s filter + 0.5 s confirmation lag by ~20 mV
    assert 3.46 < seen['WARN'][0] < 3.50 and seen['WARN'][1] == 1.0
    assert 3.36 < seen['LIMITED'][0] < 3.40 and seen['LIMITED'][1] == 0.5
    assert 3.26 < seen['FAULT'][0] < 3.30
    assert seen['FAULT'][1] == 0.0 and not seen['FAULT'][2]        # controlled stop first ...
    assert r.run(1.1)['hard_stop']                                # ... then the hard stop


def test_battery_sag_spike_ignored():
    r = Rig()
    r.v, r.i_pack = 3 * 3.62, 2.0
    r.run(5.0)
    r.v, r.i_pack = 3 * 3.62 - 8.0 * 0.09, 10.0                   # 0.5 s acceleration spike: 3.38 V/cell
    o = r.run(0.5)
    assert o['state'] == 'OK', o['reasons']
    r.v, r.i_pack = 3 * 2.9, 2.0                                  # collapse below the floor
    o = r.run(0.35)
    assert 'battery_stop' in o['latched'] and 'floor' in o['latched']['battery_stop']


def test_thermal_limit():
    r = Rig(i2t_max=1e9)
    r.cur = [1.25, 0.2, 0.2, 0.2]
    t, o = first(r, lambda o: o['state'] == 'LIMITED', 300)
    assert o['speed_scale'] == 0.5 and o['channels'][0]['t_motor'] >= 110
    t2, o = first(r, lambda o: 'overtemp' in o['latched'], 300)
    assert t2 > t and o['channels'][0]['t_motor'] >= 120 and math.isfinite(t2)


# ------------------------------------------------------------------ board-reported latches (11 Dec 2026)
# The board reports its own latches in the heartbeat (masqiller_hardware: 'status' = STATUS bits, '<axis>.flags');
# the supervisor latches them too and resets them through CLEAR_FAULTS (clear_request + grace, no deadlock).
ST_LATCHED, ST_OVERCURRENT, ST_OVERTEMP, ST_UNDERVOLT, ST_FAULT = 0x10, 0x20, 0x40, 0x04, 0x08


def board_rig():
    r = Rig()
    r.cmd = (0.0, 0.0, 0.0)
    r.run(0.3)
    return r


def test_board_overcurrent_latch_and_clear_ordering():
    r = board_rig()
    r.status, r.flags[1] = ST_LATCHED | ST_OVERCURRENT, 0x41     # board I2t tripped first (own currents low)
    o = r.run(0.02)
    assert 'overcurrent' in o['latched'] and 'board' in o['latched']['overcurrent'] and o['hard_stop']
    assert 'front_right' in o['latched']['overcurrent']
    r.c.clear_request = False
    ok, msg = r.c.reset(r.t)                                      # own I2t fine: accepted, CLEAR_FAULTS requested
    assert ok and r.c.clear_request, msg
    o = r.run(0.1)                                                # stale heartbeats while CLEAR_FAULTS is in flight
    assert 'overcurrent' not in o['latched'] and not o['hard_stop']
    r.status, r.flags[1] = 0, 0x01                                # board released it
    o = r.run(1.0)
    assert not o['latched'] and o['state'] == 'OK'


def test_board_refuses_clear_relatches():
    r = board_rig()
    r.status, r.flags[0] = ST_LATCHED | ST_OVERCURRENT, 0x41
    r.run(0.02)
    r.c.clear_request = False
    assert r.c.reset(r.t)[0] and r.c.clear_request
    o = r.run(0.4)
    assert 'overcurrent' not in o['latched']                      # inside the grace time
    o = r.run(0.2)                                                # board still above its re-arm level: back
    assert 'overcurrent' in o['latched'] and o['hard_stop']
    r.status, r.flags[0] = 0, 0x01
    assert r.c.reset(r.t)[0]
    assert not r.run(1.0)['latched']


def test_board_diag_reset_without_deadlock():
    r = board_rig()
    r.flags[2] = 0x11                                             # DIAG: held by the board until CLEAR_FAULTS
    o = r.run(0.02)
    assert 'board_fault' in o['latched']
    r.c.clear_request = False
    ok, msg = r.c.reset(r.t)                                      # never refused because of the board flag
    assert ok and r.c.clear_request, msg
    r.run(0.05)
    r.flags[2] = 0x01                                             # CLEAR_FAULTS reached the board: released
    assert not r.run(1.0)['latched']


def test_board_lv_stop_and_overtemp():
    r = board_rig()
    r.status = ST_UNDERVOLT | ST_LATCHED
    o = r.run(0.02)
    assert 'battery_stop' in o['latched'] and o['speed_scale'] == 0.0 and not o['hard_stop']   # controlled stop
    assert r.run(1.1)['hard_stop']
    r = board_rig()
    r.status, r.flags[3] = ST_OVERTEMP, 0x81                      # t_limit stage only (not latched): no latch
    o = r.run(0.1)
    assert 'overtemp' not in o['latched']
    r.status = ST_OVERTEMP | ST_LATCHED
    o = r.run(0.02)
    assert 'overtemp' in o['latched'] and 'rear_right' in o['latched']['overtemp']


def test_board_latched_unexplained():
    r = board_rig()
    r.status = 0x01 | ST_LATCHED                                  # mushroom pressed: estop, not board_latched
    o = r.run(0.02)
    assert 'estop' in o['latched'] and 'board_latched' not in o['latched']
    r.status = ST_LATCHED                                         # released, board E-stop latch still held
    o = r.run(0.6)
    assert 'board_latched' not in o['latched']                    # explained by the estop latch
    r.c.clear_request = False
    assert r.c.reset(r.t)[0] and r.c.clear_request
    o = r.run(0.6)                                                # board refused (e.g. command not zero)
    assert 'board_latched' in o['latched'] and o['hard_stop']
    r.status = 0
    assert r.c.reset(r.t)[0]
    assert not r.run(1.0)['latched']


def test_board_faults_off():
    r = Rig(board_faults=False)
    r.cmd = (0.0, 0.0, 0.0)
    r.status, r.flags[1] = ST_LATCHED | ST_OVERCURRENT | ST_UNDERVOLT, 0x41
    o = r.run(0.1)
    assert not o['latched']
