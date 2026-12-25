#!/usr/bin/env python3
"""RL bridge path test (25 Dec 2026, change_reasons/39): the contract v2 obs built through the runner's OWN ROS
callbacks (RLSkillRunner.on_imu / on_odom / on_js / scan_fn, rclpy stubbed) and the request-time skill frame
(MTObsV2.start with axis_yaw / pos0, then integrate) vs tasks_env._obs_now, element by element.

test_rl_obs.py fills RobotState directly and overwrites pos / yaw_rel with env.dr, so it never exercises the quaternion
order (MuJoCo wxyz -> ROS xyzw), the odom twist / pose callbacks, the scan frame transform in the node, or start().
This test does. Two negative controls prove it can see a yaw bug: a wxyz-as-xyzw quaternion and a flipped odom wz
must both FAIL the comparison.

Needs mujoco (run with ~/.venvs/masq_rl/bin/python); under the ROS python it prints SKIP and exits 0, like the v2
part of test_rl_obs.py. Scripts dir: argv[1] or ../scripts next to this file.
"""
import math
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
SCRIPTS = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco'))
NS = types.SimpleNamespace


def _stub_ros():
    """minimal rclpy / msg modules so rl_skill_runner imports without a ROS graph (only its callbacks are used)."""
    class _Any:
        def __init__(self, *a, **k):
            pass
    for name, kw in [('rclpy', {}), ('rclpy.node', dict(Node=_Any)),
                     ('rclpy.executors', dict(ExternalShutdownException=Exception)),
                     ('geometry_msgs', {}), ('geometry_msgs.msg', dict(Twist=_Any)), ('nav_msgs', {}),
                     ('nav_msgs.msg', dict(Odometry=_Any)), ('sensor_msgs', {}),
                     ('sensor_msgs.msg', dict(BatteryState=_Any, Imu=_Any, JointState=_Any, PointCloud2=_Any)),
                     ('std_msgs', {}), ('std_msgs.msg', dict(Float64=_Any, Float64MultiArray=_Any, String=_Any))]:
        m = types.ModuleType(name); m.__dict__.update(kw); sys.modules.setdefault(name, m)


def run(bug=None, steps=40, seed=3):
    """-> worst abs error per obs element (160,), names. bug: None | 'swap_quat' | 'flip_wz' (negative controls)."""
    import tasks_env as T
    import rl_skill_core as C
    import rl_skill_runner as RR
    fixed = ['steps', 'omni', 'ditch']                    # omni: start yaw +-pi and a goal heading -> yaw terms matter
    env = T.MultiTaskEnv(n_envs=3, seed=seed, randomize=True, fixed=fixed, auto_reset=False)
    env.reset(seed=seed); s = env.sim
    env.obs_noise = 0.0; env.imu_bias[:] = 0.0; env.odo_scale[:] = 1.0     # training augmentation off (as test_rl_obs)
    rng = np.random.default_rng(seed); clock = [0.0]
    names = __import__('json').loads(T.obs_spec())['names']

    def exact_grid(i):                                   # stands in for ElevGrid: exact env heights, fresh
        def sample(px, py):
            P = np.asarray(px).size; A = np.zeros((env.N, P)); B = np.zeros((env.N, P)); A[i] = px; B[i] = py
            return env.heights(A, B)[i]
        return NS(t=0.0, sample=sample)

    nodes = []
    for i in range(env.N):
        n = NS(st=C.RobotState(), imu_gravity=True, acc_lp=np.zeros(2), t_filtered=-1e9, elev_max_age=1e9,
               t=lambda: clock[0], elev=exact_grid(i))
        n.mark = (lambda k, n=n: n.st.stamp.__setitem__(k, clock[0]))
        n.scan_fn = (lambda pts, n=n: RR.RLSkillRunner.scan_fn(n, pts))
        nodes.append(n)
    jn = ([c + '_steer_joint' for c in C.CORNERS] + [c + '_wheel_joint' for c in C.CORNERS]
          + [c + '_lift_joint' for c in C.CORNERS] + ['width_left_joint', 'width_right_joint'])

    def feed(i):
        n = nodes[i]; w, x, y, z = s.qpos[i, 3:7]                     # MuJoCo free joint: w x y z
        q = NS(x=x, y=y, z=z, w=w) if bug != 'swap_quat' else NS(x=w, y=x, z=y, w=z)
        g = s.sens[i, 4:7]
        RR.RLSkillRunner.on_imu(n, NS(orientation=q, angular_velocity=NS(x=g[0], y=g[1], z=g[2]),
                                      linear_acceleration=NS(x=0.0, y=0.0, z=C.G)))
        od = env._odom()[i].copy()
        if bug == 'flip_wz':
            od[2] = -od[2]
        RR.RLSkillRunner.on_odom(n, NS(twist=NS(twist=NS(linear=NS(x=od[0], y=od[1]), angular=NS(z=od[2]))),
                                       pose=NS(pose=NS(orientation=q, position=NS(x=s.pos[i, 0], y=s.pos[i, 1])))), False)
        pos = list(s.delta[i]) + [0.0] * 4 + list(s.lift[i]) + list(s.width[i])
        vel = [0.0] * 4 + list(s.w[i]) + [0.0] * 6
        RR.RLSkillRunner.on_js(n, NS(name=jn, position=pos, velocity=vel))
        n.st.i_motor = env.i_hold[i].copy(); n.st.vbat = float(s.vbat[i, 0])

    obs_b = []
    for i in range(env.N):
        feed(i)
        spec = dict(C.SKILLS['steps_cross'], task=fixed[i], max_time=float(env.max_t[i]))
        # request as the BT / an operator would send it: skill x axis = world x (axis_yaw 0), robot at env.start
        # in that frame (pos0), goal [x, y, yaw] in that frame
        b = C.MTObsV2(spec, dict(goal=list(env.goal[i]), corner=int(max(env.corner[i], 0)),
                                 max_time=float(env.max_t[i])), scan_fn=nodes[i].scan_fn)
        b.start(nodes[i].st, axis_yaw=0.0, pos0=tuple(env.start[i, :2]))
        b.wheel_points = (lambda st, i=i: _env_wheel_points(s, i))   # the env's own contacts (nominal: same median)
        obs_b.append(b)
    worst = np.zeros(160)
    for k in range(steps):
        a = np.clip(rng.normal(0, 0.5, (env.N, 14)), -1, 1); a[:, 4:8] = np.abs(a[:, 4:8]) * 0.6
        a[1, 0:4] = 0.0; a[1, 4:8] = [0.6, -0.6, 0.6, -0.6]          # omni env: spin in place -> large yaw change
        env.step(a); clock[0] += env.control_dt
        o_env = env._obs_now().astype(float); o_env[:, 45:] = env._scan_now()
        for i in range(env.N):
            feed(i); obs_b[i].integrate(nodes[i].st, env.control_dt)
            o = obs_b[i].obs_t(nodes[i].st, float(s.t[i]))
            worst = np.maximum(worst, np.abs(o - o_env[i]))
    return worst, names


def _env_wheel_points(s, i):
    cy, sy = math.cos(s.yaw[i]), math.sin(s.yaw[i]); xw = s.xw[i, :, :2] - s.pos[i]
    return np.stack([cy * xw[:, 0] + sy * xw[:, 1], -sy * xw[:, 0] + cy * xw[:, 1]], 1)


def main():
    try:
        import mujoco
        mujoco.MjModel                                   # a bare 'mujoco' folder on sys.path imports as a namespace
    except (ImportError, AttributeError):
        print('SKIP test_rl_bridge_path: mujoco not importable (run with ~/.venvs/masq_rl/bin/python)')
        return 0
    _stub_ros()
    ok = True
    worst, names = run()
    g = {'prop': slice(0, 28), 'goal': slice(36, 41), 'scan': slice(45, 160)}
    print('== bridge path (runner callbacks + start/integrate) vs tasks_env._obs_now: ' +
          ', '.join(f'{k} {worst[v].max():.2g}' for k, v in g.items()))
    bad = [(names[j], float(worst[j])) for j in np.flatnonzero(worst > 1e-4)]
    if bad:
        ok = False; print(f'   FAIL: {bad[:8]}')
    for bug in ('swap_quat', 'flip_wz'):                 # negative controls: the test must catch these
        w, _ = run(bug=bug)
        j = int(np.argmax(w)); seen = w.max() > 0.05
        print(f'   negative control {bug}: max error {w.max():.3f} at {names[j]} -> {"detected" if seen else "MISSED"}')
        ok &= bool(seen)
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
