import os, sys, math, csv
os.environ.setdefault('OMP_NUM_THREADS','1')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, envload
T = envload.load('old')
w = csv.writer(open('gap_old.csv', 'w')); w.writerow(['task','seed','patch','grade','plane_tilt_deg','gap_fl','gap_fr','gap_rl','gap_rr','gap_max','gap_min'])
for task in ('slope','side','steps'):
    for seed in range(100):
        n=2; idx=1; motors = ['m555','m555']
        env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task])
        s = env.sim; orig = s.reset
        s.reset = lambda *a, **k: orig(*a, **dict(k, settle=0.0))
        env.reset(seed=seed); d = s.datas[idx]
        xw = d.xpos[s.b_wheel]; bot = xw[:, 2] - s.r
        hz = env.heights(np.tile(xw[:, 0], (n, 1)), np.tile(xw[:, 1], (n, 1)))[idx]
        gap = bot - hz
        A = np.stack([np.ones(4), xw[:, 0], xw[:, 1]], 1); _, gx, gy = np.linalg.lstsq(A, hz, rcond=None)[0]
        tilt = math.degrees(math.atan(math.hypot(gx, gy)))
        k = int(env.yos_k[idx])
        w.writerow([task, seed, k, round(float(T.YOS['grade'][k]),1), round(tilt,1)] + [round(float(g),3) for g in gap] + [round(float(gap.max()),3), round(float(gap.min()),3)])
