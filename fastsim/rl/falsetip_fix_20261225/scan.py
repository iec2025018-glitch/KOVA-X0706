import os, sys, math, json, csv, time
os.environ.setdefault('OMP_NUM_THREADS','1')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, envload
ver, out = sys.argv[1], sys.argv[2]; T = envload.load(ver)
seeds = range(int(sys.argv[3]) if len(sys.argv) > 3 else 100)
w = csv.writer(open(out, 'w')); w.writerow(['version','task','seed','patch','cls','grade','t','roll_deg','pitch_deg','z','tilt_deg','tip','diag'])
t0 = time.time()
for task in ('slope', 'side', 'steps'):
    for seed in seeds:
        n=2; idx=1; motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]
        env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task])
        obs = env.reset(seed=seed); bl = T.Baseline(env); k = int(env.yos_k[idx]); s = env.sim
        dg = json.dumps(getattr(env, 'spawn_diag', {}).get(idx, {}))
        tip = False
        for st in range(3):
            if st: obs, r, d, info = env.step(bl(obs)); tip = bool(info['tipped'][idx])
            w.writerow(['old' if ver == 'old' else 'new', task, seed, k, T.YOS['cls'][k], round(float(T.YOS['grade'][k]),1), round(float(s.t[idx]),2),
                        round(math.degrees(s.roll[idx]),2), round(math.degrees(s.pitch[idx]),2), round(float(s.zb[idx]),4),
                        round(math.degrees(math.acos(min(1, s.upg[idx]))),2), int(tip), dg if st == 0 else ''])
    print(task, 'done %.0fs' % (time.time()-t0), flush=True)
