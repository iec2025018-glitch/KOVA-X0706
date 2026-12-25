"""Regression (25 Dec): contract-v2 obs (MTObsV2) must provide action_split with the training-env scaling,
or every v2 RL skill dies at its first control step (AttributeError in rl_skill_runner.step)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import rl_skill_core as C  # noqa: E402


def test_v2_has_action_split_matching_tasks_env():
    a = np.array([1, -1, 0.5, 0, 1, 0, -1, 0.2, 1, -1, 0, 0.5, 1, 0.0])
    steer, wheel, lift, width = C.MTObsV2.action_split(a)
    assert np.allclose(steer, a[0:4] * np.pi / 2)
    assert np.allclose(wheel, a[4:8] * 10.0)
    assert np.allclose(lift, 0.04 + 0.04 * a[8:12])
    assert np.allclose(width, 0.006 + 0.114 * a[12:14])


def test_v1_and_v2_split_identical():
    rng = np.random.default_rng(0)
    for _ in range(20):
        a = rng.uniform(-1, 1, 14)
        for x, y in zip(C.MTObs.action_split(a), C.MTObsV2.action_split(a)):
            assert np.allclose(x, y)


def _v2(task):
    spec = dict(C.SKILLS['steps_cross']); spec['task'] = task
    return C.MTObsV2(spec, {'goal': [1.0, 0.0, 0.0]})


def test_v2_line_tasks_succeed_past_the_goal_point():
    """training (tasks_env / gpu_env): steps/ditch/slope/side/narrow succeed on crossing x >= goal_x - 0.1."""
    for task in ('steps', 'ditch', 'slope', 'side', 'narrow'):
        ob = _v2(task)
        ob.pos = np.array([4.22, -1.25]); ob.yaw_rel = -6.37        # the 25 Dec Yosemite kerb run: well past the point
        assert ob.outcome()[0] == 'succeeded', task
        ob.pos = np.array([0.85, 0.0])                               # short of the line
        assert ob.outcome()[0] is None, task
        ob.pos = np.array([0.91, 0.5])                               # on the line, off-axis: still a success (as trained)
        assert ob.outcome()[0] == 'succeeded', task


def test_v2_point_tasks_keep_their_tolerances():
    ob = _v2('slip'); ob.pos = np.array([1.1, 0.1]); ob.yaw_rel = 0.1
    assert ob.outcome()[0] == 'succeeded'
    ob.yaw_rel = 0.5
    assert ob.outcome()[0] is None
