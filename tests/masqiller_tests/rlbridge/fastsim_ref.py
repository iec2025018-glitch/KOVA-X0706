#!/usr/bin/env python3
"""fastsim reference for the Gazebo trials: slope policy vs heuristic vs straight 0.2 m/s (BT follow), board angle
fixed per run, motor = the yaml gm37_555pm_12v_250rpm_enc (Gazebo default), other DR as in training."""
import math, os, sys, json
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/rl')); sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import rl_envs as R, envs as E, rl_skill_core as C
def gm37(rng, cls, ymot, *_):
    v = dict(ymot['variants']['gm37_555pm_12v_250rpm_enc']); v['no_load_rpm'] = float(v['no_load_rpm']) * rng.uniform(0.92, 1.08)
    v['stall_torque_kgcm'] = float(v['stall_torque_kgcm']) * rng.uniform(0.85, 1.15); return v, 4.0e-6
R.motor_spec = gm37
pol = C.Policy(os.path.expanduser('~/rl_runs/slope/best_policy.npz'))
out = {}
for deg in (10.0, 15.0):
    for mode in ('rl', 'heuristic', 'straight'):
        N = 60; env = R.SlopeClimbDR(n_envs=N, randomize=True, seed=5, motor_class='m330', auto_reset=False, deg=(deg, deg))
        obs = env.reset(seed=5); env.angle[:] = math.radians(deg); env.sim.terrain.angle = env.angle; env.sim.terrain.bind(N)
        obs = env._obs(); prev = obs.copy(); a_prev = np.zeros((N, 3)); alive = np.ones(N, bool); succ = np.zeros(N, bool); tip = np.zeros(N, bool)
        for k in range(int(env.max_time / env.control_dt) + 2):
            if mode == 'rl':
                o = obs.copy(); o[:, 18] = np.clip(o[:, 18], math.radians(3), math.radians(12))   # the runner's clip
                pv = prev.copy(); pv[:, 18] = o[:, 18]
                a = np.stack([pol(np.concatenate([o[i], pv[i], a_prev[i]])) for i in range(N)])
            elif mode == 'heuristic':
                a = E.heuristic(env, obs)
            else:
                a = np.stack([np.full(N, 0.4), np.zeros(N), np.clip(-2.0 * np.sin(env.sim.yaw), -1, 1)], 1)
            a = np.clip(a, -1, 1); prev = obs; a_prev = a
            obs, r, d, info = env.step(a)
            nw = d & alive; succ[nw] = info['success'][nw]; tip[nw] = info['tipped'][nw]; alive &= ~d
            if not alive.any(): break
        out[f'{int(deg)}deg_{mode}'] = dict(success=round(float(succ.mean()), 3), tipped=round(float(tip.mean()), 3))
        print(int(deg), mode, out[f'{int(deg)}deg_{mode}'], flush=True)
print('FASTSIM_REF ' + json.dumps(out))
