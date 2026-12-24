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


WIDE = {'lane_width': 2.0}                               # known open floor (the sim trap lanes)


def test_core_sequence_succeeds():
    core = plant(se.EscapeCore(0, (1.0, 0.0), 0.16, params=WIDE), js_of([0.04] * 4), [0.42, 0.0], 0.0)
    names = [p for _, p in core.stats['phases']]
    assert core.ok, core.reason
    assert names[:6] == ['STOP', 'ORIENT', 'LEAN', 'TRIPOD', 'CHECK', 'PULL'] and names[-1] == 'DONE'
    assert core.stats['exit_used'] == 'retrace_outward'
    # unknown lane (default): same sequence, straight retrace
    core = plant(se.EscapeCore(0, (1.0, 0.0), 0.16), js_of([0.04] * 4), [0.42, 0.0], 0.0)
    assert core.ok and core.stats['exit_used'] == 'retrace' and core.stats['lane'] == 'narrow'


def test_exit_vector_retrace_outward():
    core = se.EscapeCore(0, (1.0, 0.0), 0.16, params=WIDE)   # FL, driven forward: back and to the left
    _, e = core.exits[0]
    assert e[0] < -0.8 and e[1] > 0.4
    core = se.EscapeCore(3, (1.0, 0.0), 0.16, params=WIDE)   # RR: back and to the right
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
        self.escape_lane_width = 0.0; self.heading_guard_on = True; self.heading_guard_params = {}
        self.cmds = []; self.ovr = []; self.events = []

    def extract_heading_guard(self, bb): return M.MissionBT.extract_heading_guard(self, bb)
    def extract_skip_reason(self, s, bb): return M.MissionBT.extract_skip_reason(self, s, bb)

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


# ---------------------------------------------------------------- v3.1 heading guard (Yosemite Y3, 24 Dec)
def test_turn_room_rule():
    assert not se.turn_room_ok(None) and not se.turn_room_ok(0.0) and not se.turn_room_ok(float('nan'))
    assert abs(se.sweep_radius() - 0.331) < 0.002
    assert not se.turn_room_ok(0.80)                     # < 2 (0.331 + 0.10) = 0.86 m
    assert se.turn_room_ok(1.0)


def test_heading_guard_corrects_and_trips():
    g = se.HeadingGuard(0.0)
    assert g.step(0.0, math.radians(5)) < 0 and not g.tripped        # corrects back toward yaw0
    g = se.HeadingGuard(0.0)
    yaw, t = 0.0, 0.0
    while not g.tripped and t < 3.0:                     # Y3: 25 deg/s the guard did not command
        g.step(t, yaw); yaw += math.radians(25) * 0.1; t += 0.1
    assert g.tripped and math.degrees(yaw) < 15 and 'rate' in g.reason
    g = se.HeadingGuard(0.0)                              # slow creep: caught by the error limit
    yaw, t = 0.0, 0.0
    while not g.tripped and t < 20:
        g.step(t, yaw); yaw += math.radians(3) * 0.1; t += 0.1
    assert g.tripped and 12 <= math.degrees(yaw) < 13.5
    g = se.HeadingGuard(0.0)                              # starts 20 deg off (after a trip): may come back, not lose more
    g.step(0.0, math.radians(20))
    g.step(0.1, math.radians(20))
    assert not g.tripped and g.step(0.2, math.radians(19.5)) < 0


def plant_yaw(core, js, xy, t, push_wz, steps=2000, dt=0.1, yaw=0.0):
    """translation moves the body; while it translates, an anchored wheel adds push_wz rad/s of yaw (the Y3 rocks)."""
    ymax = 0.0
    while not core.done and steps:
        out = core.step(t, tuple(xy), yaw, 0.0, 0.0, js, None)
        if out['lifts']:
            for k, c in enumerate(C):
                q = js[f'{c}_lift_joint']
                js[f'{c}_lift_joint'] = q + max(-0.0012, min(0.0012, out['lifts'][k] - q))
        vx, vy, wz = out['twist']
        moving = math.hypot(vx, vy) > 0.02
        xy[0] += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt; xy[1] += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
        yaw += (wz + (push_wz if moving else 0.0)) * dt
        ymax = max(ymax, abs(yaw)); t += dt; steps -= 1
    return core, ymax


def test_core_guard_holds_mild_yaw_moment():
    core, ymax = plant_yaw(se.EscapeCore(3, (-1.0, 0.0), 0.16), js_of([0.04] * 4), [0.0, 0.0], 0.0, push_wz=0.05)
    assert core.ok, core.reason
    assert math.degrees(ymax) < 5 and core.stats['heading_trips'] == 0


def test_core_heading_trip_wide_drops_to_straight_then_stops():
    # a yaw moment the guard cannot hold (0.45 rad/s > wz_max 0.3): never rotates on; straight mode, then FAILED
    core, ymax = plant_yaw(se.EscapeCore(3, (-1.0, 0.0), 0.16, params=WIDE), js_of([0.04] * 4), [0.0, 0.0], 0.0,
                           push_wz=0.45)
    assert core.done and not core.ok and core.reason.startswith('heading not held'), core.reason
    assert core.stats['heading_trips'] == 2 and core.stats['lane'].startswith('narrow')
    assert [e for e, _ in core.exits] == ['retrace', 'forward']
    assert math.degrees(ymax) < 25                       # Y3 unguarded: 63 deg


def test_select_probe_trip_hands_over_straight():
    sc = se.SelectCore(3, (-1.0, 0.0), 0.16, params=WIDE)
    js = js_of([0.04] * 4); xy = [0.0, 0.0]; yaw = 0.0; t = 0.0
    while sc.esc is None and t < 5:
        out = sc.step(t, tuple(xy), yaw, 0.0, 0.0, js, None)
        driven = math.hypot(*out['twist'][:2]) > 0.02      # stuck (no translation); driven wheels rotate the body
        yaw += (out['twist'][2] + (0.45 if driven else 0.0)) * 0.1; t += 0.1
    assert sc.esc is not None and not sc.esc.wide and math.degrees(yaw) < 15
    assert sc.esc.P['yaw_ref'] == 0.0


class Y3Stub(StubNode):
    """Extract leaf plant: rear wheels hooked on rocks, the body does not translate but yaws push_wz rad/s while
    the wheels are driven (Y3 300-330 s: 1 -> 49 deg in 2 s, 63 deg at the end)."""
    def __init__(self, push_wz=0.45, guard=True, lane=0.0):
        super().__init__()
        self.y = 0.0; self.push = push_wz; self.heading_guard_on = guard; self.escape_lane_width = lane
        self.v_extract = 0.2; self.min_move = 0.12; self.clear_s = 0.8; self.rstatus = {}; self.last_dir = math.pi
        self.ymax = 0.0

    def yaw(self): return self.y
    def lift(self, i): return self.js[f'{C[i]}_lift_joint']
    def wheel_states(self): return ['OK', 'OK', 'OK', 'STUCK']
    def blocked_toward(self, th): return False
    def drive_dir(self, th, v, wz=0.0): return M.MissionBT.drive_dir(self, th, v, wz)

    def advance(self, dt=0.1):
        if self.cmds:
            vx, vy, wz = self.cmds[-1]
            self.y += (wz + (self.push if math.hypot(vx, vy) > 0.02 else 0.0)) * dt
            self.ymax = max(self.ymax, abs(self.y))
        self.clock += dt


def run_extract(n, s, bb, secs=16.0):
    tree = bt.Tree(M.Extract('x_' + s, n, s), bb)
    st = bt.RUNNING; t = 0.0
    while st == bt.RUNNING and t < secs:
        st = tree.tick(); n.advance(); t += 0.1
    return st, t


def test_y3_reverse_extraction_unguarded_reproduces_the_spin():
    n = Y3Stub(guard=False)
    bb = dict(strategies=['reverse'], stuck_corners=[3], recover_count=1)
    st, _ = run_extract(n, 'reverse', bb)
    assert st == bt.FAILURE and math.degrees(n.ymax) > 45          # the Y3 failure: parked sideways


def test_y3_reverse_extraction_guarded_stops_and_goes_straight():
    n = Y3Stub()
    bb = dict(strategies=['reverse', 'push_pull', 'unload_reverse', 'traction_vector', 'lift_forward'],
              stuck_corners=[3], recover_count=1)
    st, t = run_extract(n, 'reverse', bb)
    assert st == bt.FAILURE and t < 1.5 and math.degrees(n.ymax) < 15
    assert bb['heading_tripped'] and any(k == 'heading_trip' for k, _ in n.events)
    # after the trip: nothing that is not lift + straight runs
    for s in ('reverse', 'push_pull', 'traction_vector'):
        n.events.clear()
        st, t = run_extract(n, s, bb)
        assert st == bt.FAILURE and t < 0.15 and n.events[0][0] == 'extract_skip', (s, n.events[:2])
    n.events.clear(); n.cmds.clear()
    st, t = run_extract(n, 'unload_reverse', bb)
    assert any(k == 'extract_start' for k, _ in n.events)
    assert math.degrees(n.ymax) < 25                                # it stops again instead of spinning to 63 deg
    assert all(abs(c[2]) <= 0.15 + 1e-9 for c in n.cmds)          # after a trip only a slow correction


def test_traction_vector_needs_known_wide_lane():
    bb = dict(strategies=['traction_vector'], stuck_corners=[3], recover_count=1)
    n = Y3Stub(push_wz=0.0)
    st, t = run_extract(n, 'traction_vector', bb)
    assert st == bt.FAILURE and t < 0.15 and n.events[0] == ('extract_skip', dict(strategy='traction_vector',
                                                                                  why='lane_narrow_or_unknown'))
    n = Y3Stub(push_wz=0.0, lane=2.0)
    n.events.clear()
    bb = dict(strategies=['traction_vector'], stuck_corners=[3], recover_count=1)
    run_extract(n, 'traction_vector', bb, secs=1.0)
    assert any(k == 'extract_start' for k, _ in n.events)


def test_leaf_escape_narrow_by_default():
    n = StubNode()
    leaf = M.EscapeStuckWheel('esc', n)
    bt.Tree(leaf, dict(stuck_class='corner_in_hole', stuck_corners=[0], recover_count=1)).tick()
    core = leaf.core.esc if getattr(leaf.core, 'esc', None) else leaf.core
    assert core is not None
    e = se.EscapeCore(0, (1.0, 0.0), None, dict(leaf.core.args[3]))
    assert not e.wide and [k for k, _ in e.exits] == ['retrace', 'forward']
