#!/usr/bin/env python3
"""env-steps/s per task (one process, 30 envs, physics-only model: CAD meshes excluded, no rendering), random
actions with the scripted policy mixed in. Writes results/bench_tasks.json. 1 control step = 0.05 s of robot time."""
import json, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import tasks_env as T
if os.name == 'nt':
    import ctypes; ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)
out = {}
for task in T.ACTIVE:
    env = T.MultiTaskEnv(30, seed=3, fixed=[task], visual=False); env.fixed = None; env.tasks = [task]; env.task_p = np.array([1.0])
    env.levels[task] = 0.5; o = env.reset(); bl = T.Baseline(env); rng = np.random.default_rng(0)
    for _ in range(10): o, r, d, info = env.step(bl(o))
    t = time.perf_counter(); n = 0
    while time.perf_counter() - t < 20.0:
        a = 0.5 * bl(o) + 0.5 * rng.uniform(-1, 1, (env.N, T.ACT_DIM)); o, r, d, info = env.step(a); n += env.N
    sps = n / (time.perf_counter() - t); out[task] = round(sps, 1)
    print('%-6s %6.0f env-steps/s per process (%.0f x real time per process)' % (task, sps, sps * 0.05), flush=True)
m = mj = None
out['model'] = dict(ngeom=env.sim.m0.ngeom, nmesh=env.sim.m0.nmesh, timestep=env.sim.m0.opt.timestep, substeps_per_control=env.ticks)
os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
json.dump(out, open(os.path.join(HERE, 'results', 'bench_tasks.json'), 'w'), indent=1); print(out)
