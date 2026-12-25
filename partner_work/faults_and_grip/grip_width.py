#!/usr/bin/env python3
"""Feels the grip, then chooses its width and decides whether a side slope is safe.   grip_width.py <kit> <out dir> [n] [seed]
Step 1, on flat ground: front wheels push against the rear wheels until a pair slips -> grip (calibrated on other robots, seed 11).
Step 2: the slope angle is known (IMU). If the slope is steeper than the grip allows (with a margin) the rover refuses. Otherwise it takes the narrowest width that is still
0.08 (tan) away from tipping. Compared with always narrow, always wide, and a rover that assumes average grip. Slopes 5 to 30 deg, grip 0.2 to 1.0."""
import csv, math, os, sys
kit, out = map(os.path.abspath, sys.argv[1:3]); N = int((sys.argv[3:4] or ['100'])[0]); SEED = int((sys.argv[4:5] or ['777'])[0]); os.environ['HOME'] = kit; os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
import numpy as np, tasks_env as T, masq_mj as M
T.YOS_TASKS = {}
def env(n, seed, mu, deg):
    e = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class='m555', auto_reset=False, fixed=['side'])
    def st(i, h, m): e._floor(i, x1=8.); T.M.set_gravity(e.sim, i, math.radians(deg[i]), 0.); e.goal[i] = (2.5, 0, 0)
    e._setup_side = st; e.reset(seed=seed); [e.sim.set_mu(i, mu[i]) for i in range(n)]; return e
def probe(n, seed, mu):
    e = env(n, seed, mu, np.zeros(n)); s = e.sim; v, _, _ = T.m555_spec(np.random.default_rng(0), s.ymot, False); Nr, R, kt, i0, eta, _ = M.MP.motor_constants(v); Ko = kt * Nr; a = np.zeros((n, T.ACT_DIM)); a[:, 12:14] = -.006 / .114
    for _ in range(30): e.step(a)
    rn = np.random.default_rng(seed + 5); F = []
    for q in range(160): w = min(.4, .4 * q / 100); a[:, 4:8] = np.array([1, 1, -1, -1]) * w / 10; e.step(a); F.append(eta * Ko * np.maximum(np.abs(s.i_motor) * e.i_gain[:, None] + rn.normal(0, .03, (n, 4)) - i0, 0) / s.r)
    F = np.array(F); F = np.stack([np.convolve(F[:, i, j], np.ones(8) / 8, 'same') for i in range(n) for j in range(4)], 1).reshape(len(F), n, 4); return np.minimum(F[20:, :, :2].mean(2).max(0), F[20:, :, 2:].mean(2).max(0)) / (16.31 * 9.81 / 4)
mc = np.random.default_rng(20).uniform(.2, 1., 100); A = np.polyfit(probe(100, 11, mc), mc, 1); rg = np.random.default_rng(SEED + 9); mu = rg.uniform(.2, 1., N); deg = rg.uniform(5, 30, N) * rg.choice([-1, 1], N); est = np.clip(np.polyval(A, probe(N, SEED, mu)), .1, 1.1)
tan = np.tan(np.radians(np.abs(deg))); HC = .26                                     # height of the centre of mass above the ground at 40 mm lift
def width(t): return np.clip(((t + .08) * HC * 2 + .06 - .476) / 2, -.12, .108)     # half-track that keeps tan(tip) = slope + 0.08, plus 30 mm per side for the lean
can = tan < mu * .97                                                                  # physics: could any rover of this kind hold here at all?
pol = {'always narrow (236 mm)': (np.full(N, -.12), np.ones(N, bool)), 'always wide (692 mm)': (np.full(N, .108), np.ones(N, bool)), 'assumes average grip 0.6': (width(tan), tan < .6 * .85), 'feels the grip': (width(tan), tan < est * .85)}; rows = []
print(f'grip error {np.abs(est - mu).mean():.3f} | {can.sum()} of {N} slopes are physically possible', flush=True)
for nm, (W, go) in pol.items():
    e = env(N, SEED, mu, deg); s = e.sim; B = T.Baseline(e); o = e._obs(); al = go.copy(); ok = np.zeros(N, bool); bad = np.zeros(N, bool); trk = .476 + 2 * W
    for q in range(int(30 / e.control_dt)):
        a = B(o); a[:, 12:14] = ((W - .006) / .114)[:, None]
        if q * e.control_dt < 4: a[:, 4:8] = 0
        o, _, d, inf = e.step(a); bad |= al & (inf['tipped'] | (np.abs(s.pos[:, 1]) > .5)); ok |= al & d & inf['success'] & ~bad; al &= ~(d | bad)
        if not al.any(): break
    bad |= go & ~ok; g = go & ok
    print(f'{nm:26s} | drove {go.sum():3d} | crossed {ok.sum():3d} | slid or tipped or stuck {bad.sum():3d} | refused {(~go).sum():3d}, of which {(~go & can).sum()} were possible | mean track of those driven {trk[go].mean()*1000:.0f} mm', flush=True)
    rows += [[nm, i, round(float(mu[i]), 3), round(float(est[i]), 3), round(float(deg[i]), 1), round(float(trk[i]), 3), int(go[i]), int(ok[i]), int(bad[i])] for i in range(N)]
csv.writer(open(f'{out}/grip_width.csv', 'w', newline='')).writerows([['policy', 'episode', 'true_grip', 'felt_grip', 'slope_deg', 'track_m', 'drove', 'crossed', 'failed']] + rows)
