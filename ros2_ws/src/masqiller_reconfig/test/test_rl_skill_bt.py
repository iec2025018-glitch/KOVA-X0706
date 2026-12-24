"""mission_bt RLSkill leaf (opt-in rl_skills, 24 Dec RL bridge), no ROS graph, no sim.
Run: python3 -m pytest -q test_rl_skill_bt.py
The runner is faked through n.rl_status; the fallback is the real extraction Fallback order (RLSkill first, then the
HeadingGuard-guarded extractions)."""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts')); sys.path.insert(0, HERE)
import bt_lite as bt  # noqa: E402
import mission_bt as M  # noqa: E402
from test_stuck_escape import Y3Stub  # noqa: E402


class Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(json.loads(m.data))


class RLStub(Y3Stub):
    def __init__(self, **kw):
        super().__init__(**kw)
        self.rl_slope_deg = 8.0; self.rl_max_s = 50.0; self.rl_cooldown_s = 10.0
        self.rl_skill_for_class = {'corner_in_hole': 'stuck_escape', 'axle_in_ditch': 'ditch_cross', 'default': 'stuck_escape',
                                   'blocked_front': None}
        self.rl_params = {}; self.rl_status = None; self.pub_rl = Pub()

    def pitch_deg(self): return math.degrees(self.rp[1])

    def runner(self, state, reason='x', skill=None):
        if not self.pub_rl.msgs and skill is None:
            return                                                   # no request yet
        self.rl_status = dict(state=state, skill=skill or self.pub_rl.msgs[-1]['skill'], reason=reason, t=self.clock)


def tick_until(tree, n, secs, hook=None):
    st = bt.RUNNING; t = 0.0
    while st == bt.RUNNING and t < secs:
        if hook:
            hook(t)
        st = tree.tick(); n.advance(); t += 0.1
    return st, t


def test_off_adds_nothing():
    class Off:
        rl_skills = False; rl_terrain = True
    assert M.MissionBT.rl_leaves(Off()) == [] and M.MissionBT.rl_slope_branch(Off(), lambda bb: set()) == []


def test_success_requests_the_class_skill_with_corner():
    n = RLStub()
    bb = dict(stuck_class='corner_in_hole', stuck_corners=[2], recover_count=1)
    tree = bt.Tree(M.RLSkill('rl', n), bb)
    st, _ = tick_until(tree, n, 5.0, hook=lambda t: n.runner('running') if 0.2 < t < 1.0 else
                       (n.runner('succeeded', 'corner on plane') if t >= 1.0 else None))
    req = n.pub_rl.msgs[0]
    assert st == bt.SUCCESS and req['skill'] == 'stuck_escape' and req['params']['corner'] == 2
    assert bb['last_extract'] == 'rl_stuck_escape' and bb['rl_running'] is None
    assert n.cmds[-1] == (0, 0, 0)                                  # stops on the hand-back


def test_pitched_chooses_slope_and_ditch_gets_travel_axis():
    n = RLStub(); n.rp = (0.0, math.radians(-12)); n.last_dir = 0.7
    bt.Tree(M.RLSkill('rl', n), dict(stuck_class='axle_in_ditch')).tick()
    assert n.pub_rl.msgs[-1]['skill'] == 'slope_climb'
    n2 = RLStub(); n2.last_dir = 0.7
    bt.Tree(M.RLSkill('rl', n2), dict(stuck_class='axle_in_ditch')).tick()
    assert n2.pub_rl.msgs[-1]['skill'] == 'ditch_cross' and n2.pub_rl.msgs[-1]['params']['axis_yaw'] == 0.7


def test_failure_falls_back_to_the_heading_guard_escape():
    """the runner turns the robot 0.5 rad and fails: the Fallback goes on to the guarded extraction, which holds the
    heading from BEFORE the RL skill (heading0 recorded at RLSkill start)."""
    n = RLStub(push_wz=0.0)
    bb = dict(stuck_class='corner_in_hole', stuck_corners=[3], recover_count=1,
              strategies=['reverse', 'push_pull', 'unload_reverse', 'traction_vector', 'lift_forward'])
    fb = bt.Fallback('extract', [M.RLSkill('rl', n)] + [M.Extract('extract_' + s, n, s) for s in bb['strategies']]
                     + [M.RecoveryFailed('extraction_exhausted', n)])
    tree = bt.Tree(fb, bb)

    def runner(t):
        if t < 2.0:
            n.y = 0.25 * t                                          # the policy yaws the robot
            n.runner('running')
        else:
            n.runner('failed', 'timeout 45 s')
    for _ in range(25):
        runner(_ * 0.1); tree.tick(); n.clock += 0.1
    kinds = [k for k, _ in n.events]
    assert 'rl_skill_fail' in kinds and 'extract_start' in kinds and kinds.index('rl_skill_fail') < kinds.index('extract_start')
    assert abs(bb['heading0']) < 1e-9                               # the pre-RL heading, not 0.5 rad
    for _ in range(10):
        tree.tick(); n.advance()
    assert n.cmds and n.cmds[-1][2] < 0                             # the guard steers back toward heading0


def test_no_runner_and_no_skill_fail_fast():
    n = RLStub()
    st, t = tick_until(bt.Tree(M.RLSkill('rl', n), dict(stuck_class='corner_in_hole')), n, 10.0)
    assert st == bt.FAILURE and 3.0 <= t <= 3.3 and n.events[-1][1]['reason'] == 'no_runner_status'
    n2 = RLStub()
    assert bt.Tree(M.RLSkill('rl', n2), dict(stuck_class='blocked_front')).tick() == bt.FAILURE and not n2.pub_rl.msgs


def test_halt_cancels():
    n = RLStub()
    leaf = M.RLSkill('rl', n); bb = dict(stuck_class='corner_in_hole')
    tree = bt.Tree(leaf, bb)
    tree.tick(); n.runner('running'); tree.tick()
    leaf.on_stop(None)
    assert n.pub_rl.msgs[-1] == {'cancel': True} and bb['rl_running'] is None


def test_real_tree_off_identical_on_adds_four():
    import rclpy
    from rclpy.parameter import Parameter
    os.environ.setdefault('ROS_DOMAIN_ID', '92'); os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    if not rclpy.ok():
        rclpy.init()

    def walk(node, out):
        out.append(type(node).__name__ + ':' + str(getattr(node, 'name', '?')))
        for c in (getattr(node, 'children', None) or []):
            walk(c, out)
        return out
    trees = {}
    orig = rclpy.node.Node.__init__
    for on in (False, True):
        def init(self, name, **kw):
            orig(self, name + ('_on' if on else '_off'), parameter_overrides=[Parameter('rl_skills', value=on)])
        rclpy.node.Node.__init__ = init
        try:
            n = M.MissionBT()
        finally:
            rclpy.node.Node.__init__ = orig
        trees[on] = walk(n.tree.root, []); n.destroy_node()
    off, on = trees[False], trees[True]
    assert [x for x in on if 'rl_' not in x] == off                # off = the tree without the RL nodes
    assert sorted(set(on) - set(off)) == ['Condition:rl_slope_needed', 'RLSkill:rl_skill', 'RLSkill:rl_slope_climb',
                                          'Sequence:rl_slope'] or len(on) - len(off) == 4
    i = on.index('Sequence:extract') if 'Sequence:extract' in on else [k for k, x in enumerate(on) if x.endswith(':extract')][0]
    assert on[i + 1] == 'RLSkill:rl_skill'                          # first in the extraction fallback


if __name__ == '__main__':
    import pytest
    sys.exit(pytest.main(['-q', __file__]))
