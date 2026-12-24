"""Unit tests for stuck_escape.py and the mission_bt EscapeStuckWheel leaf (no ROS graph, no sim).
Run: python3 -m pytest -q test_stuck_escape.py"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import stuck_escape as se  # noqa: E402
import bt_lite as bt  # noqa: E402
import mission_bt as M  # noqa: E402

C = se.CORNERS


def js_of(lifts, susp=(-0.01,) * 4):
    js = {f'{c}_lift_joint': l for c, l in zip(C, lifts)}
    js.update({f'{c}_suspension_joint': s for c, s in zip(C, susp)})
    return js


def test_h_rel_flat_and_twist():
    assert abs(se.h_rel(js_of([0.04] * 4), 0)) < 1e-9
    # tripod posture for FL: stuck 0, adjacent 80 mm, diagonal 0 -> FL wheel 160 mm above the plane of the others
    assert abs(se.h_rel(js_of([0.0, 0.08, 0.08, 0.0]), 0) - 0.16) < 1e-9
    # FL suspension at full droop in a hole (wheel 25 mm lower than the others)
    assert se.h_rel(js_of([0.04] * 4, (-0.035, -0.01, -0.01, -0.01)), 0) < -0.02


def test_low_corner_from_attitude():
    # nose down (pitch +) and left down (roll -): FL lowest
    c, d = se.low_corner(js_of([0.04] * 4), math.radians(-5), math.radians(5))
    assert c == 0 and d > 0.015
    c, d = se.low_corner(js_of([0.04] * 4), math.radians(5), math.radians(-5))
    assert c == 3


def test_detector_needs_no_progress_and_low_corner():
    det = se.StuckDetector()
    js = js_of([0.04] * 4)
    r = None
    for k in range(40):                                  # driven, not moving, FL low
        r = det.update(0.1 * k, (0.12, 0.0), (0.4, 0.0), 0.0, math.radians(-5), math.radians(5), js) or r
    assert r and r['corner'] == 0
    det = se.StuckDetector()
    r = None
    for k in range(40):                                  # driven and moving: no trigger
        r = det.update(0.1 * k, (0.12, 0.0), (0.012 * k, 0.0), 0.0, math.radians(-5), math.radians(5), js) or r
    assert r is None


def plant(core, js, xy, t, steps=1500, dt=0.1, stall=False):
    while not core.done and steps:
        out = core.step(t, tuple(xy), 0.0, 0.0, 0.0, js, None)
        if out['lifts']:
            for k, c in enumerate(C):
                q = js[f'{c}_lift_joint']
                js[f'{c}_lift_joint'] = q + max(-0.0012, min(0.0012, out['lifts'][k] - q))
        if not stall:
            xy[0] += out['twist'][0] * dt; xy[1] += out['twist'][1] * dt
        t += dt; steps -= 1
    return core


def test_core_sequence_succeeds():
    core = plant(se.EscapeCore(0, (1.0, 0.0), 0.16), js_of([0.04] * 4), [0.42, 0.0], 0.0)
    names = [p for _, p in core.stats['phases']]
    assert core.ok, core.reason
    assert names[:6] == ['STOP', 'ORIENT', 'LEAN', 'TRIPOD', 'CHECK', 'PULL'] and names[-1] == 'DONE'
    assert core.stats['exit_used'] == 'retrace_outward'


def test_exit_vector_retrace_outward():
    core = se.EscapeCore(0, (1.0, 0.0), 0.16)            # FL, driven forward: back and to the left
    _, e = core.exits[0]
    assert e[0] < -0.8 and e[1] > 0.4
    core = se.EscapeCore(3, (1.0, 0.0), 0.16)            # RR: back and to the right
    assert core.exits[0][1][1] < -0.4


def test_core_stall_tries_all_exits_then_fails():
    core = plant(se.EscapeCore(0, (1.0, 0.0), 0.16), js_of([0.04] * 4), [0.42, 0.0], 0.0, stall=True)
    assert core.done and not core.ok and 'stalled' in core.reason


class Pub:
    def publish(self, _):
        pass


class StubNode:
    def __init__(self):
        self.clock = 0.0; self.js = js_of([0.04] * 4); self.rp = (0.0, 0.0); self.p = [0.42, 0.0]
        self.last_dir = 0.0; self.escape_classes = ['corner_in_hole', 'stuck_corner', 'no_progress']
        self.escape_depth_min = 0.015; self.escape_params = {}; self.motor_state = None; self.escape_mode = 'select'
        self.cmds = []; self.ovr = []; self.events = []

    def t(self): return self.clock
    def xy(self): return tuple(self.p)
    def yaw(self): return 0.0
    def send(self, vx, vy, wz): self.cmds.append((vx, vy, wz))
    def stop(self): self.send(0, 0, 0)
    def override(self, l): self.ovr.append(l)
    def event(self, k, d=None): self.events.append((k, d))


def test_leaf_success_and_disabled():
    n = StubNode()
    leaf = M.EscapeStuckWheel('esc', n)
    bb = dict(stuck_class='corner_in_hole', stuck_corners=[0])
    tree = bt.Tree(leaf, bb)
    st = None
    for _ in range(1500):
        st = tree.tick()
        if n.ovr and n.ovr[-1]:
            for k, c in enumerate(C):
                q = n.js[f'{c}_lift_joint']
                n.js[f'{c}_lift_joint'] = q + max(-0.0012, min(0.0012, n.ovr[-1][k] - q))
        if n.cmds:
            n.p[0] += n.cmds[-1][0] * 0.1; n.p[1] += n.cmds[-1][1] * 0.1
        n.clock += 0.1
        if st != bt.RUNNING:
            break
    assert st == bt.SUCCESS, n.events[-3:]
    # wrong class -> FAILURE at once (the RQ2 strategies run)
    leaf2 = M.EscapeStuckWheel('esc', StubNode())
    assert bt.Tree(leaf2, dict(stuck_class='axle_in_ditch', stuck_corners=[0, 1])).tick() == bt.FAILURE
    # parameter off: no leaf in the tree
    class Off:
        stuck_escape = False
    assert M.MissionBT.stuck_escape_leaves(Off()) == []


def test_lean_guard_blocks_pull_when_body_tips_into_trap():
    # v2 failure: tripod lifts reached, h_rel reads 'clear' but the body leans 25 deg toward the stuck FL corner
    core = se.EscapeCore(0, (1.0, 0.0), 0.16)
    assert not core.lean_ok(math.radians(-14), math.radians(25))
    assert core.lean_ok(0.0, 0.0)
    js = js_of([0.0, 0.08, 0.08, 0.0])
    t = 0.0
    for _ in range(200):                                  # held in the tipped attitude: never reaches PULL
        core.step(t, (0.4, 0.0), 0.0, math.radians(-14), math.radians(25), js, None)
        t += 0.1
    assert 'PULL' not in [p for _, p in core.stats['phases']]


def test_select_rolls_when_drive_can_and_lifts_when_not():
    # drive can roll out: body moves back, the low corner disappears -> 'rolled' without lifting
    sc = se.SelectCore(0, (1.0, 0.0), 0.16)
    js = js_of([0.04] * 4); xy = [0.42, 0.0]; t = 0.0
    while not sc.done and t < 10:
        out = sc.step(t, tuple(xy), 0.0, 0.0, 0.0, js, None)
        xy[0] += out['twist'][0] * 0.1; t += 0.1
    assert sc.ok and 'rolled' in sc.reason
    # drive cannot: no motion during the probe -> hands over to the lift escape
    sc = se.SelectCore(0, (1.0, 0.0), 0.16)
    js = js_of([0.04] * 4); xy = [0.42, 0.0]; t = 0.0
    while not sc.done and t < 120:
        out = sc.step(t, tuple(xy), 0.0, 0.0, 0.0, js, None)
        if out['lifts']:
            for k, c in enumerate(C):
                q = js[f'{c}_lift_joint']; js[f'{c}_lift_joint'] = q + max(-0.0012, min(0.0012, out['lifts'][k] - q))
        if sc.esc is not None:
            xy[0] += out['twist'][0] * 0.1; xy[1] += out['twist'][1] * 0.1
        t += 0.1
    assert sc.ok and sc.esc is not None and 'placed' in sc.reason


def test_nogate_ablation_pulls_before_tripod_done():
    core = plant(se.EscapeCore(0, (1.0, 0.0), 0.16, params={'gate': False}), js_of([0.04] * 4), [0.42, 0.0], 0.0)
    names = [p for _, p in core.stats['phases']]
    assert 'CHECK' not in names and 'PULL' in names
