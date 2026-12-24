#!/usr/bin/env python3
"""Unit test (24 Dec 2026): rl_skill_core.LiteObs built from robot-side signals matches the fastsim env's obs.

For a fastsim SlopeClimbDR / SlipRecoveryDR rollout (random-ish actions, DR on, obs noise off) every control step's
true state is turned into what the ROS callbacks would deliver:
  odom twist   = body-frame velocity ALONG the tilted base (the inverse of the horizontal projection)
  IMU          = roll / pitch; odom yaw = yaw; joint_states = steer / wheel speed / lift / width; battery = vbat
then the runner's obs code (the same functions the node calls) is compared element by element with env._obs().
Two checks:
  A  mapping, IMU acceleration given (units / frames / ordering / normalisation): the skill-frame position is set from the env, so every
     element except the two estimated ones must match to 1e-5; tip margin p95 within 0.06, mean |slip| p95 within 0.05
     (estimated: spring compression from the quasi-static load model; masq_lite computes margin_tip BEFORE its acc
     update in the same substep, so hard braking steps differ by up to ~0.15: a one-physics-step lag in the env)
  B  dead reckoning: LiteObs.integrate over the episode vs the env position (drift reported, < 5 cm over 5 s)
Contract v2 (MuJoCo tasks_env 'deployable-v1', 160): MTObsV2 from canned robot signals (IMU roll / pitch / gyro, the
/odom wheel-FK twist = tasks_env._odom, joint_states, motor currents, battery, goal / corner from the request) vs
tasks_env._obs_now() for ditch / stuck / steps episodes, noise off:
  A  exact terrain heights at the env's own wheel contacts: every element to 1e-4 (float32 env obs)
  B  reference height at the NOMINAL wheel points (what the node computes): scan error reported
  C  heights through ElevGrid from a 5 cm cell map (as /elevation_map/cells): scan error reported (quantisation)
Run: ~/.venvs/masq_rl/bin/python test_rl_obs.py   (exit 0 = pass)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/rl'))
import rl_skill_core as C          # noqa: E402
import rl_envs as R                # noqa: E402

NAMES = ['vx', 'vy', 'wz', 'roll', 'pitch', 'steer_fl', 'steer_fr', 'steer_rl', 'steer_rr', 'w_fl', 'w_fr', 'w_rl',
         'w_rr', 'vbat', 'tip_margin', 'mean_slip', 'lift', 'width', 't0', 't1', 't2', 't3']
TOL = {14: 0.06, 15: 0.05}


def robot_state(s, i, imu_acc=True):
    st = C.RobotState()
    st.acc_h = s.acc[i].copy() if imu_acc else None     # IMU: specific force - gravity, horizontal body-yaw axes
    st.roll = float(s.roll[i]); st.pitch = float(s.pitch[i]); st.yaw = float(s.yaw[i])
    Vh = s.V[i]
    cr, sr = math.cos(st.roll), math.sin(st.roll); cp, sp = math.cos(st.pitch), math.sin(st.pitch)
    vyb = Vh[1] / cr; vxb = (Vh[0] - sp * sr * vyb) / cp          # invert RobotState.horizontal_velocity
    st.vb = np.array([vxb, vyb, Vh[2]])
    st.steer = s.delta[i].copy(); st.w = s.w[i].copy(); st.lift = s.lift[i].copy(); st.width = s.width[i].copy()
    st.vbat = float(s.vbat[i, 0])
    return st


def run(task, steps=100, seed=7, imu_acc=True):
    env = R.TASKS[task](n_envs=4, randomize=True, seed=seed, motor_class='m555', auto_reset=False)
    obs = env.reset(seed=seed); env.obs_noise = 0.0; obs = env._obs()
    spec = dict(C.SKILLS['slope_climb' if task == 'slope' else 'slip_recovery'])
    rng = np.random.default_rng(seed)
    worst = np.zeros(22); fails = []; est = {14: [], 15: []}
    builders = []
    for i in range(env.N):
        b = C.LiteObs(spec, {'angle_deg': math.degrees(env.angle[i])} if task == 'slope' else {})
        st = robot_state(env.sim, i)
        # skill frame = env world frame: axis yaw 0, origin such that pos matches
        b.start(st, axis_yaw=0.0, pos0=tuple(env.sim.pos[i]))
        if task == 'slope':
            b.p['angle_range_deg'] = (0.0, 90.0)
        builders.append(b)
    drift = np.zeros(env.N)
    for k in range(steps):
        a = np.clip(rng.normal(0, 0.4, (env.N, 3)) + [0.6, 0, 0], -1, 1)
        obs, r, d, info = env.step(a); env.obs_noise = 0.0; obs = env._obs()
        for i, b in enumerate(builders):
            st = robot_state(env.sim, i, imu_acc)
            b.integrate(st, env.control_dt)
            drift[i] = max(drift[i], float(np.hypot(*(b.pos - env.sim.pos[i]))) if k < 100 else 0)
            pos_dr = b.pos.copy(); b.pos = env.sim.pos[i].copy()           # check A with the true position
            o = b.obs(st); b.pos = pos_dr
            err = np.abs(o - obs[i]); worst = np.maximum(worst, err)
            for j in est:
                est[j].append(err[j])
            for j, e in enumerate(err):
                if j not in TOL and e > 1e-5:
                    fails.append((k, i, NAMES[j], float(o[j]), float(obs[i, j])))
    for j, tol in TOL.items():                    # estimated elements: 95th percentile within tolerance
        p95 = float(np.percentile(est[j], 95))
        print(f'   {NAMES[j]}: error p50 {np.percentile(est[j], 50):.4f} p95 {p95:.4f} max {max(est[j]):.3f} (tol p95 {tol})')
        if p95 > tol:
            fails.append(('p95', NAMES[j], p95))
    return worst, fails, drift


def run_v2(steps=40, seed=3):
    sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco'))
    import tasks_env as T
    fixed = ['ditch', 'stuck', 'steps']
    env = T.MultiTaskEnv(n_envs=3, seed=seed, randomize=False, fixed=fixed, auto_reset=False)
    env.reset(seed=seed); s = env.sim; rng = np.random.default_rng(seed)
    assert T.OBS_DIM == 160 and np.allclose(T.SCAN, C.SCAN2), 'tasks_env scan grid / size changed: update contract v2'
    assert C.MT_MAX_T == dict(T.MAX_T), f'skill_time_frac budgets differ: runner {C.MT_MAX_T} vs tasks_env {T.MAX_T}'
    names = json.loads(T.obs_spec())['names']
    worst = {m: np.zeros(160) for m in 'ABC'}; fails = []; dr_err = 0.0
    drb = {}                                                          # one dead-reckoning builder per env
    for k in range(steps):
        a = np.clip(rng.normal(0, 0.5, (env.N, 14)), -1, 1); a[:, 4:8] = np.abs(a[:, 4:8]) * 0.6
        env.step(a); o_env = env._obs_now().astype(float); odo = env._odom()
        if k == 0:
            odo0 = odo
        else:
            for i in range(env.N):                                     # the runner's integrate() vs env.dr
                st0 = C.RobotState(); st0.vb_wheel = odo[i].copy(); drb[i].integrate(st0, env.control_dt)
        for i in drb:
            dr_err = max(dr_err, float(np.abs(np.r_[drb[i].pos, drb[i].yaw_rel] - env.dr[i]).max()))
        # training-side augmentation removed for the comparison (the robot's own latency replaces it): the scan in
        # _obs_now is 4 steps old (sbuf) -> compare with the fresh _scan_now(); the current is the 10 Hz held value
        # (i_hold) = what /motor_model/state carries -> the canned message gets that value
        o_env[:, 45:] = env._scan_now()
        for i in range(env.N):
            if k == 0:                                                 # dead reckoning from the episode start pose
                b0 = C.MTObsV2(dict(family='mt_modules', task=fixed[i], max_time=40.0, npz=''), {})
                b0.pos = env.start[i, :2].copy(); b0.yaw_rel = float(env.start[i, 2]); drb[i] = b0
                st0 = C.RobotState(); st0.vb_wheel = odo0[i].copy(); drb[i].integrate(st0, env.control_dt)
            st = C.RobotState()
            st.roll, st.pitch, st.yaw = float(s.roll[i]), float(s.pitch[i]), float(s.yaw[i])
            st.gyro = s.sens[i, 4:7].copy(); st.vb_wheel = odo[i].copy(); st.steer = s.delta[i].copy()
            st.w = s.w[i].copy(); st.i_motor = env.i_hold[i].copy(); st.lift = s.lift[i].copy()
            st.width = s.width[i].copy(); st.vbat = float(s.vbat[i, 0])
            cy, sy = math.cos(st.yaw), math.sin(st.yaw); X, Y = s.pos[i]
            def world(pts):
                return X + cy * pts[:, 0] - sy * pts[:, 1], Y + sy * pts[:, 0] + cy * pts[:, 1]
            def exact(pts):
                px, py = world(pts); return _h(env, i, px, py)
            g = C.ElevGrid(0.05); gx, gy = np.meshgrid(np.arange(X - 1.5, X + 1.5, 0.05) + 0.025, np.arange(Y - 1.5, Y + 1.5, 0.05) + 0.025)
            g.update(gx.ravel(), gy.ravel(), _h(env, i, gx.ravel(), gy.ravel()))
            for mode in 'ABC':
                spec = dict(family='mt_modules', task=fixed[i], max_time=float(env.max_t[i]), npz='')
                b = C.MTObsV2(spec, dict(goal=list(env.goal[i]), corner=int(max(env.corner[i], 0)), max_time=float(env.max_t[i])),
                              scan_fn=exact if mode != 'C' else (lambda pts: g.sample(*world(pts))))
                b.start(st, axis_yaw=0.0, pos0=(X, Y))
                b.pos = env.dr[i, :2].copy(); b.yaw_rel = float(env.dr[i, 2])  # skill frame = world, pose = env.dr
                if mode == 'A':                                                      # the env's own wheel contacts
                    xw = s.xw[i, :, :2] - s.pos[i]
                    b.wheel_points = lambda _st, xw=xw: np.stack([cy * xw[:, 0] + sy * xw[:, 1], -sy * xw[:, 0] + cy * xw[:, 1]], 1)
                o = b.obs_t(st, float(s.t[i]))
                err = np.abs(o - o_env[i]); worst[mode] = np.maximum(worst[mode], err)
                if mode == 'A':
                    for j in np.flatnonzero(err > 1e-4):
                        fails.append((k, fixed[i], names[j], float(o[j]), float(o_env[i, j])))
    print(f'   dead reckoning (MTObsV2.integrate vs tasks_env.dr): max error {dr_err:.1e}')
    if dr_err > 1e-6:
        fails.append(('dead_reckoning', dr_err))
    return worst, fails, names


def _h(env, i, px, py):
    """terrain height of env i at world points (the env's own heights(), one env)."""
    P = np.asarray(px).size
    pxa = np.zeros((env.N, P)); pya = np.zeros((env.N, P)); pxa[i] = px; pya[i] = py
    return env.heights(pxa, pya)[i]


def main():
    ok = True
    try:
        worst, fails, names = run_v2()
        g = {'prop': slice(0, 28), 'task': slice(28, 36), 'goal': slice(36, 41), 'stuck': slice(41, 45), 'scan': slice(45, 160)}
        print('== contract v2 (160): worst error per group, A exact heights / B nominal wheel points / C 5 cm ElevGrid')
        for m in 'ABC':
            print(f'   {m}: ' + ', '.join(f'{k} {worst[m][v].max():.2g}' for k, v in g.items()))
        print('   scan max error: ' + ', '.join(f'{m} {worst[m][45:].max() * 10:.1f} cm' for m in 'BC'))
        if fails:
            ok = False; print(f'   FAIL A: {len(fails)} element-steps, first: {fails[:6]}')
    except ImportError as e:
        print(f'== contract v2 skipped (MuJoCo env not importable: {e})')
    for task in ('slope', 'slip'):
        w2, f2, _ = run(task, imu_acc=False)
        print(f'== {task} (info) tip margin from the DIFFERENTIATED 20 Hz velocity instead of the IMU: worst error '
              f'{w2[14]:.3f} ({len(f2)} element-steps over tolerance) -> the node uses the IMU accelerometer')
        worst, fails, drift = run(task)
        print(f'== {task}: worst |obs_runner - obs_env| per element')
        print('   ' + ', '.join(f'{n} {w:.2g}' for n, w in zip(NAMES, worst)))
        print(f'   dead-reckoning drift over {100 * 0.05:.0f} s (max per env, m): {np.round(drift, 4).tolist()}')
        if fails:
            ok = False
            print(f'   FAIL {len(fails)} element-steps, first: {fails[:5]}')
        if drift.max() > 0.05:
            ok = False; print('   FAIL dead-reckoning drift > 5 cm')
    # policy forward: npz actor == the trainer's formula on a random input
    for p in ('slope', 'slip'):
        path = os.path.expanduser(f'~/rl_runs/{p}/best_policy.npz')
        if os.path.exists(path):
            pol = C.Policy(path); x = np.random.default_rng(0).normal(0, 1, pol.in_dim)
            d = np.load(path); h = np.clip((x - d['obs_mean']) / np.sqrt(d['obs_var'] + 1e-8), -10, 10)
            h = np.tanh(d['pi_0_weight'] @ h + d['pi_0_bias']); h = np.tanh(d['pi_2_weight'] @ h + d['pi_2_bias'])
            ref = np.clip(d['pi_4_weight'] @ h + d['pi_4_bias'], -1, 1)
            e = float(np.abs(pol(x) - ref).max()); print(f'== policy {p}: in {pol.in_dim} out {pol.out_dim}, forward err {e:.1e}')
            ok &= e < 1e-5
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
