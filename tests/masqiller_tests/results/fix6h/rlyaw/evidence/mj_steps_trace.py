import sys, os, math, json
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco'))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import tasks_env as T, rl_skill_core as C
npz = sys.argv[1]; mode = sys.argv[2] if len(sys.argv) > 2 else 'env'
N = 6
pol = C.Policy(os.path.expanduser(npz))
env = T.MultiTaskEnv(n_envs=N, seed=11, randomize=True, fixed=['steps'] * N, auto_reset=False)
obs = env.reset(seed=11)
def tf(o):
    o = o.copy()
    if mode == 'gz_neg_gyro': o[:, 4] *= -1
    if mode == 'neg_wz': o[:, 7] *= -1
    if mode == 'neg_steer': o[:, 8:12] *= -1
    if mode == 'neg_sin': o[:, 39] *= -1
    if mode == 'neg_goal_y': o[:, 37] *= -1
    if mode == 'mirror_scan':
        sc = o[:, 45:].reshape(N, 5, 23); o[:, 45:] = sc[:, ::-1].reshape(N, -1)
    if mode == 'zero_scan': o[:, 45:] = 0
    return o
obs = tf(obs); prev = obs.copy(); ap = np.zeros((N, 14)); alive = np.ones(N, bool); res = ['run'] * N
y0 = env.sim.yaw.copy(); yawacc = np.zeros(N); ylast = env.sim.yaw.copy()
first = None
for k in range(int(30 / 0.05) + 2):
    a = np.stack([pol(np.concatenate([obs[i], prev[i], ap[i]])) for i in range(N)]); a = np.clip(a, -1, 1)
    if k == 0: first = a.copy()
    prev = obs; ap = a
    obs, r, d, info = env.step(a); obs = tf(obs)
    dy = np.arctan2(np.sin(env.sim.yaw - ylast), np.cos(env.sim.yaw - ylast)); ylast = env.sim.yaw.copy(); yawacc += dy * alive
    for i in np.flatnonzero(d & alive):
        res[i] = 'succ' if info['success'][i] else 'tip' if info['tipped'][i] else 'timeout'
    alive &= ~d
    if k % 10 == 0 and k <= 120: print(f' t {k*0.05:.1f} yaw0 {yawacc[0]:+.2f} yaw1 {yawacc[1]:+.2f} x0 {env.dr[0,0]:.2f} w0 {np.round(a[0,4:8],2).tolist()} wmeas0 {np.round(env.sim.w[0],1).tolist()}')
    if not alive.any(): break
print(mode, 'results', res, 'net yaw', np.round(yawacc, 2).tolist(), 'x', np.round(env.dr[:, 0], 2).tolist())
print(' step0 wheel', np.round(first[:, 4:8], 2).tolist()[:3]); print(' step0 steer', np.round(first[:, 0:4], 2).tolist()[:3])
