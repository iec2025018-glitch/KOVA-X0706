"""re-measure on Yosemite patches: video-helper episode convention (record_rl_videos.run: n = 2, env slot 1 = Yosemite,
MultiTaskEnv(seed=s, randomize, 555-weighted motors, fixed=[task]), env.reset(seed=s), policy input [o, o_prev, a_prev])."""
import os, sys, math, json, csv, time
os.environ.setdefault('OMP_NUM_THREADS','1')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, envload
ver, task, ctrl, out = sys.argv[1:5]; seeds = range(*[int(v) for v in sys.argv[5].split(':')]) if len(sys.argv) > 5 else range(100)
T = envload.load(ver); M = T.M
P = None if ctrl == 'baseline' else M.NpzPolicy(os.path.expanduser(ctrl))
if P is not None: assert P.od == 2 * T.OBS_DIM + T.ACT_DIM
new = not os.path.exists(out); f = open(out, 'a'); w = csv.writer(f)
if new: w.writerow(['version','task','ctrl','seed','patch','rot','grade','redraws','outcome','time_s','final_x','t0_tilt_deg'])
t0 = time.time()
for seed in seeds:
    n=2; idx=1; motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]
    env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task])
    obs = env.reset(seed=seed); assert env.on_yos[idx]
    tilt0 = math.degrees(math.acos(min(1, env.sim.upg[idx])))
    if P is None:
        bl = T.Baseline(env); pol = lambda o: bl(o)
    else:
        st = {'prev': obs.copy(), 'a': np.zeros((env.N, T.ACT_DIM))}
        def pol(o):
            a = P(np.concatenate([o, st['prev'], st['a']], 1)); st['prev'] = o; st['a'] = a; return a
    res = 'timeout'; tend = None
    for _ in range(int(T.MAX_T[task] / env.control_dt) + 3):
        obs, r, d, info = env.step(pol(obs))
        if d[idx]:
            res = 'success' if info['success'][idx] else 'tipped' if info['tipped'][idx] else 'timeout'; tend = float(env.sim.t[idx]); break
    if tend is None: tend = float(env.sim.t[idx])
    dg = getattr(env, 'spawn_diag', {}).get(idx, {})
    w.writerow(['old' if ver == 'old' else 'new', task, 'baseline' if P is None else ('rl_cpu' if 'swerve_metrics' in ctrl else 'rl_gpu'), seed,
                int(env.yos_k[idx]), int(getattr(env, 'yos_rot', np.zeros(2, int))[idx]), round(float(T.YOS['grade'][env.yos_k[idx]]),1),
                len(dg.get('rejected', [])), res, round(tend, 2), round(float(env.sim.pos[idx, 0]), 3), round(tilt0, 2)]); f.flush()
print(ver, task, ctrl, 'done %.0fs' % (time.time() - t0), flush=True)
