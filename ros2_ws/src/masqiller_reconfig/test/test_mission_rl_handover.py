"""mission_bt: a new block after a successful RL extraction starts a fresh recovery (25 Dec, change_reasons/34).
No ROS graph, no sim: python3 -m pytest -q test_mission_rl_handover.py

Replay of the Yosemite kerb trials (rlbridge/runs/steps_*): kerbs 40 / 60 / 80 mm 2.2 m apart. Kerb 1 stalls the
wheels (detector trigger), RL steps_cross crosses it (+1.92 m); the policy then flags kerb 2 'path_blocked'
(steps_cpufixtip_rec: 0.1 s after rl_skill_ok) and the old tree waited in BlockedStop -> mission_failed path_blocked.
The subtree is the real one (MissionBT.build order): failed > recovery(stuck_check, Stop/Classify/Extract/Resume) >
path_blocked(BlockedStop) > drive. The node methods under test are MissionBT's own, bound to a stub plant.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import bt_lite as bt  # noqa: E402
import mission_bt as M  # noqa: E402

DT = 0.1
STRATS = ('reverse', 'push_pull', 'unload_reverse', 'traction_vector', 'lift_forward')


class Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(json.loads(m.data))


class Kerbs:
    """stub MissionBT + plant: faces at x (odom, lane along +x); 'stuck' = wheels stall there (detector), 'block' =
    the policy flags path_blocked there (wheels OK). RL outcomes are scripted per request."""
    def __init__(self, faces=((0.0, 'stuck'), (2.2, 'block'), (4.4, 'block')), rl=('ok', 'ok', 'ok'), **kw):
        self.faces = list(faces); self.rl_plan = list(rl)
        self.clock = 0.0; self.p = [-0.5, 0.0]; self.last_dir = 0.0; self.cmd = (0.0, 0.0, 0.0)
        self.bb = {}; self.events = []; self.prog = []; self.nav_active = False; self.t_blocked = None
        self.no_progress_s = 4.0; self.no_progress_m = 0.04; self.blocked_s = 0.6
        self.v_extract = 0.2; self.min_move = 0.12; self.clear_s = 0.8; self.cautious_s = 8.0
        self.max_recoveries = 4; self.max_recoveries_total = 12; self.new_obstacle_m = 0.5
        self.obstacle_guard = True; self.blocked_tol = 0.6; self.blocked_wait = 20.0
        self.heading_guard_on = False; self.escape_lane_width = 0.0; self.rp = (0.0, 0.0)
        self.strategy_table = {'corner_in_hole': list(STRATS), 'stuck_corner': list(STRATS),
                               'axle_in_ditch': ['reverse', 'push_pull', 'unload_reverse', 'lift_forward'],
                               'blocked_front': ['reverse'], 'no_progress': ['reverse', 'push_pull'],
                               'default': ['reverse', 'push_pull', 'unload_reverse']}
        self.rl_skills = True; self.rl_blocked_recover = True
        self.rl_slope_deg = 90.0; self.rl_max_s = 50.0; self.rl_cooldown_s = 10.0; self.rl_params = {}
        self.rl_skill_for_class = {k: 'steps_cross' for k in list(self.strategy_table)}
        self.rl_status = None; self.pub_rl = Pub(); self.rl_seen = 0; self.rl_due = None
        for k, v in kw.items():
            setattr(self, k, v)

    # MissionBT's own logic
    stuck_check = M.MissionBT.stuck_check
    obstacle_progress = M.MissionBT.obstacle_progress
    new_obstacle = M.MissionBT.new_obstacle
    obstacle_count = M.MissionBT.obstacle_count
    blocked_recover_check = M.MissionBT.blocked_recover_check
    blocked_toward = M.MissionBT.blocked_toward
    drive_dir = M.MissionBT.drive_dir
    extract_heading_guard = M.MissionBT.extract_heading_guard
    extract_skip_reason = M.MissionBT.extract_skip_reason

    # plant
    def face(self):
        """the next face not crossed yet, if the robot stands at it."""
        for f, kind in self.faces:
            if self.p[0] < f + 0.02:
                return (f, kind) if self.p[0] >= f - 0.05 else None
        return None

    @property
    def rstatus(self):
        fc = self.face()
        return dict(flags=['path_blocked'] if fc and fc[1] == 'block' else [], heading=0.0,
                    clear=dict(clear_m=0.0, v_cap=0.0) if fc and fc[1] == 'block' else {})

    def wheel_states(self):
        fc = self.face()
        return ['STUCK', 'STUCK', 'BLOCKED', 'BLOCKED'] if fc and fc[1] == 'stuck' else ['OK'] * 4

    def t(self): return self.clock
    def xy(self): return tuple(self.p)
    def yaw(self): return 0.0
    def lift(self, i): return 0.0
    def pitch_deg(self): return 0.0
    def path_heading(self): return 0.0
    def goal_reached(self): return False
    def nav_pause(self): pass
    def policy(self, c): pass
    def override(self, l): pass
    def send(self, vx, vy, wz): self.cmd = (vx, vy, wz)
    def stop(self): self.send(0.0, 0.0, 0.0)
    def event(self, k, d=None): self.events.append((round(self.clock, 1), k, d))

    def step(self):
        """one 0.1 s plant step: integrate the last command; the fake rl_skill_runner answers 1 s after a request."""
        vx, vy, _ = self.cmd
        self.p[0] += vx * DT; self.p[1] += vy * DT
        reqs = [m for m in self.pub_rl.msgs if 'skill' in m]
        if len(reqs) > self.rl_seen:
            self.rl_seen = len(reqs); self.rl_due = self.clock + 1.0
            self.rl_status = dict(state='running', skill=reqs[-1]['skill'], t=self.clock)
        if self.rl_due is not None and self.clock >= self.rl_due:
            self.rl_due = None
            out = self.rl_plan.pop(0) if self.rl_plan else 'fail'
            if out == 'ok':
                self.p[0] += 1.92                                   # 'crossed the goal line (x 1.92 >= 1.90)'
            self.rl_status = dict(state='succeeded' if out == 'ok' else 'failed', skill=reqs[-1]['skill'],
                                  reason='crossed the goal line' if out == 'ok' else 'timeout 30 s', t=self.clock)
        self.clock += DT


class Drive(bt.Action):
    """Navigate stand-in: 0.2 m/s along +x; held at a face (the policy's speed cap 0 there)."""
    def __init__(self, n):
        super().__init__('navigate'); self.n = n

    def update(self):
        self.n.send(0.0 if self.n.face() else 0.2, 0.0, 0.0)
        return bt.RUNNING


def tree_of(n):
    C = bt.Condition
    recovery = bt.Sequence('recover', [
        M.StopRobot('stop', n), M.Classify('classify', n),
        bt.Fallback('extract', [M.RLSkill('rl_skill', n)] + [M.Extract('extract_' + s, n, s) for s in STRATS]
                    + [M.RecoveryFailed('extraction_exhausted', n)]),
        M.Resume('resume', n)])
    root = bt.ReactiveFallback('root', [
        bt.ReactiveSequence('failed', [C('mission_failed', lambda bb: bool(bb.get('failed'))), M.Hold('hold', n)]),
        bt.ReactiveSequence('recovery', [C('stuck', lambda bb: n.stuck_check()), recovery]),
        bt.ReactiveSequence('path_blocked', [C('blocked_ahead', lambda bb: n.blocked_toward(n.path_heading())),
                                             M.BlockedStop('blocked_stop', n)]),
        Drive(n)])
    return bt.Tree(root, n.bb)


def run(n, secs=200.0, until=None):
    tree = tree_of(n)
    for _ in range(int(secs / DT)):
        tree.tick(); n.step()
        if n.bb.get('failed') or (until and until(n)):
            break
    return n


def kinds(n, k):
    return [e for e in n.events if e[1] == k]


def test_three_kerbs_each_rl_success_then_fresh_extraction():
    """the fix: kerb 2 and 3 'path_blocked' right after an RL success -> a new recovery (class blocked_front,
    steps_cross), each on a new obstacle with its own count; no mission_failed; past the last kerb."""
    n = run(Kerbs(), secs=120.0, until=lambda n: n.p[0] > 6.4)
    assert not n.bb.get('failed'), n.events[-6:]
    assert len(kinds(n, 'rl_skill_ok')) == 3 and n.p[0] > 6.3
    trig = [e[2]['trigger'] for e in kinds(n, 'stuck')]
    assert trig == ['detector', 'path_blocked', 'path_blocked']
    cls = [e[2]['cls'] for e in kinds(n, 'classify')]
    assert cls == ['stuck_corner', 'blocked_front', 'blocked_front']
    assert all(e[2]['skill'] == 'steps_cross' for e in kinds(n, 'rl_skill_start'))
    assert [e[2]['id'] for e in kinds(n, 'new_obstacle')] == [2, 3]
    assert n.bb['obstacle_id'] == 3 and n.bb['obstacle_n'] == 1 and n.bb['recover_count'] == 3


def test_old_behaviour_reproduced_when_off():
    """rl_blocked_recover false: the bug as in steps_cpufixtip_rec (rl_skill_ok, then path_blocked -> 20 s ->
    mission_failed path_blocked, no second extraction)."""
    n = run(Kerbs(rl_blocked_recover=False), secs=80.0)
    assert n.bb.get('failed') == 'path_blocked'
    assert len(kinds(n, 'rl_skill_ok')) == 1 and len(kinds(n, 'rl_skill_start')) == 1
    t_ok, t_fail = kinds(n, 'rl_skill_ok')[0][0], kinds(n, 'mission_failed')[0][0]
    assert 20.0 <= t_fail - t_ok <= 23.0


def test_block_without_a_previous_success_stays_blockedstop():
    """a never-drivable block before any extraction: BlockedStop as before (no attempt, mission_failed 20 s later)."""
    n = run(Kerbs(faces=((0.0, 'block'),)), secs=40.0)
    assert n.bb.get('failed') == 'path_blocked' and not kinds(n, 'stuck') and not kinds(n, 'rl_skill_start')


def test_same_obstacle_after_reverse_is_not_new():
    """RL fails on kerb 1, the scripted reverse succeeds (0.3 m back), the drive returns to the same face: same
    obstacle (progress < new_obstacle_m); a detector-opened obstacle that then reads 'path_blocked' keeps
    BlockedStop (existing behaviour)."""
    n = Kerbs(faces=((0.0, 'stuck'),), rl=('fail',))
    run(n, secs=12.0, until=lambda n: bool(kinds(n, 'resume')))
    assert kinds(n, 'extract_ok') and n.bb['obstacle_n'] == 1
    assert n.new_obstacle(n.bb) is False                          # 0.3 m behind where the recovery began
    n.faces = [(0.0, 'block')]                                    # same place, now flagged by the policy
    run(n, secs=40.0)
    assert n.bb.get('failed') == 'path_blocked' and len(kinds(n, 'stuck')) == 1 and not kinds(n, 'new_obstacle')


def test_per_obstacle_cap_on_a_block_opened_obstacle():
    """kerb 2 (block-opened, new obstacle) where RL always fails: reverse, return, retry ... at most max_recoveries
    recoveries on that obstacle, then BlockedStop -> mission_failed path_blocked (it cannot loop)."""
    n = run(Kerbs(faces=((0.0, 'stuck'), (2.2, 'block')), rl=('ok',) + ('fail',) * 10), secs=300.0)
    on2 = [e for e in kinds(n, 'stuck') if e[2]['trigger'] == 'path_blocked']
    assert len(on2) == n.max_recoveries and n.bb['obstacle_id'] == 2 and n.bb['obstacle_n'] == n.max_recoveries
    assert n.bb.get('failed') == 'path_blocked'
    assert n.bb['recover_count'] == 1 + n.max_recoveries


def test_total_cap():
    """max_recoveries_total stops a new-obstacle recovery: 2 allowed -> kerb 3's block is BlockedStop."""
    n = run(Kerbs(max_recoveries_total=2), secs=120.0)
    assert len(kinds(n, 'rl_skill_ok')) == 2 and n.bb['recover_count'] == 2
    assert n.bb.get('failed') == 'path_blocked'


def test_total_cap_in_resume():
    """detector stalls on four kerbs, each crossed by RL: per-obstacle counts stay 1, the total cap ends it."""
    faces = tuple((2.2 * i, 'stuck') for i in range(4))
    n = run(Kerbs(faces=faces, rl=('ok',) * 4, max_recoveries_total=3), secs=120.0)
    assert n.bb.get('failed') == 'too_many_recoveries_total' and n.bb['recover_count'] == 4
    assert n.bb['obstacle_n'] == 1


def test_new_obstacle_m_zero_is_the_old_mission_wide_count():
    """new_obstacle_m 0: one count over the mission (old rule): 5 stalls on 5 kerbs, all crossed -> the 5th
    recovery ends with too_many_recoveries, as before."""
    faces = tuple((2.2 * i, 'stuck') for i in range(5))
    n = run(Kerbs(faces=faces, rl=('ok',) * 5, new_obstacle_m=0.0, rl_blocked_recover=False), secs=150.0)
    assert n.bb.get('failed') == 'too_many_recoveries' and n.bb['recover_count'] == 5 and n.bb['obstacle_n'] == 5
    # with the per-obstacle count the same course passes
    n2 = run(Kerbs(faces=faces, rl=('ok',) * 5), secs=150.0, until=lambda n: n.p[0] > 2.2 * 4 + 1.9)
    assert not n2.bb.get('failed') and len(kinds(n2, 'rl_skill_ok')) == 5 and n2.bb['obstacle_n'] == 1


def test_resume_without_obstacle_count_uses_recover_count():
    """stubs / callers without the per-obstacle bookkeeping: Resume falls back to recover_count (old rule)."""
    class S:
        cautious_s = 8.0; max_recoveries = 4; prog = []
        def __init__(self): self.ev = []
        def t(self): return 0.0
        def policy(self, c): pass
        def event(self, k, d=None): self.ev.append(k)
    s = S(); r = M.Resume('resume', s); r.bb = dict(recover_count=5)
    r.update()
    assert r.bb['failed'] == 'too_many_recoveries'


def test_runner_finish_logs_success_and_failure_without_raising():
    """rl_skill_runner.finish: INFO for succeeded and WARN for failed from two call sites. The old one-line
    (info if ok else warning)(...) raised 'Logger severity cannot be changed between calls' at the first change
    (Yosemite runs: the runner died -> bt_timeout, then no_runner_status for every later RL attempt)."""
    import rclpy.logging
    import rl_skill_runner as R
    lg = rclpy.logging.get_logger('test_rl_handover_runner')
    def with_one_site(ok):                                          # the old finish() call, one call site
        (lg.info if ok else lg.warning)(
            'x')
    with_one_site(True)
    raised = False
    try:
        with_one_site(False)
    except ValueError:
        raised = True
    assert raised                                                   # test power: the old pattern raises

    class Run:
        active = None; ctl_timer = None; status = {}
        def get_logger(self): return rclpy.logging.get_logger('test_rl_handover_finish')
        def send(self, *a): pass
        def t(self): return 0.0
        def publish_status(self, extra=None): self.pub = extra
    r = Run()
    for st in ('succeeded', 'failed', 'succeeded', 'failed'):
        R.RLSkillRunner.finish(r, st, 'x')
        assert r.status['state'] == st


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main(['-q', __file__]))
