import os, sys, math
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/fastsim/mujoco'))
import numpy as np, tasks_env as T
mj = T.M.mujoco; errs = []
for task, seed in (('slope', 4), ('slope', 38), ('side', 0), ('side', 30), ('steps', 41)):
    env = T.MultiTaskEnv(2, seed=seed, randomize=True, motor_class=['m555','m555'], auto_reset=False, fixed=[task]); env.reset(seed=seed)
    i = 1; m, d = env.sim.models[i], env.sim.datas[i]; rng = np.random.default_rng(0)
    pts = rng.uniform(-2.5, 2.5, (200, 2)); gid = np.zeros(1, np.int32)
    for px, py in pts:
        dist = mj.mj_ray(m, d, np.array([px, py, 5.0]), np.array([0, 0, -1.0]), np.array([0, 0, 1, 0, 0, 0], np.uint8), 1, -1, gid)
        if gid[0] == env.gyos: errs.append(5.0 - dist - float(env._yos_h(i, np.array([px]), np.array([py]))[0]))
e = np.abs(np.array(errs)); print('n %d  |mujoco hfield - tasks_env heights|: median %.4f m, p99 %.4f m, max %.4f m' % (len(e), np.median(e), np.percentile(e, 99), e.max()))
