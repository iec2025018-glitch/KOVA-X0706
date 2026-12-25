import sys, os, math
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco')); sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import tasks_env as T, rl_skill_core as C
pol = C.Policy(os.path.expanduser(sys.argv[1])); onehot = sys.argv[2]; N = 6
env = T.MultiTaskEnv(n_envs=N, seed=5, randomize=True, fixed=['ditch'] * N, auto_reset=False)
obs = env.reset(seed=5)
def tf(o):
    o = o.copy()
    if onehot == 'steps':
        o[:, 28:36] = 0; o[:, 28 + T.TASKS.index('steps')] = 1; o[:, 27] *= 40.0 / 30.0
    return o
obs = tf(obs); prev = obs.copy(); ap = np.zeros((N, 14)); alive = np.ones(N, bool); res = ['run'] * N; yacc = np.zeros(N); yl = env.sim.yaw.copy()
for k in range(int(40 / 0.05) + 2):
    a = np.clip(np.stack([pol(np.concatenate([obs[i], prev[i], ap[i]])) for i in range(N)]), -1, 1); prev = obs; ap = a
    obs, r, d, info = env.step(a); obs = tf(obs)
    dy = np.arctan2(np.sin(env.sim.yaw - yl), np.cos(env.sim.yaw - yl)); yl = env.sim.yaw.copy(); yacc += dy * alive
    for i in np.flatnonzero(d & alive): res[i] = 'succ' if info['success'][i] else 'tip' if info['tipped'][i] else 'timeout'
    alive &= ~d
    if not alive.any(): break
print(onehot, 'ditch w', np.round(env.ditch_w, 3).tolist(), res, 'net yaw', np.round(yacc, 2).tolist(), 'x', np.round(env.dr[:, 0], 2).tolist())
