#!/usr/bin/env python3
"""Feels the ground: the front wheels push gently forwards against the rear wheels until a pair slips. The motor current
at the slip gives the grip. Uses motor current, wheel speed and nominal robot values only.  grip_sense.py <kit> <out dir> [n]"""
import csv, os, sys
kit, out = map(os.path.abspath, sys.argv[1:3]); N = int((sys.argv[3:4] or ['100'])[0]); os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
import numpy as np, tasks_env as T
T.YOS_TASKS = {}; Z = T.ACT_DIM
def probe(seed):
    e = T.MultiTaskEnv(N, seed=seed, randomize=True, motor_class='m555', auto_reset=False, fixed=['side'])
    e._setup_side = lambda i, h, mu: e._floor(i); e.reset(seed=seed); s = e.sim; mu = np.random.default_rng(seed + 9).uniform(0.2, 1.0, N)
    for i in range(N): s.set_mu(i, mu[i])
    import masq_mj as M
    v, _, _ = T.m555_spec(np.random.default_rng(0), s.ymot, False); Nr, R, kt, i0, eta, _ = M.MP.motor_constants(v); Ko = kt * Nr
    a = np.zeros((N, Z)); a[:, 12:14] = -0.006 / 0.114; x0 = s.pos.copy()
    for _ in range(30): e.step(a)
    noise = np.random.default_rng(seed + 5); F = []; Wh = []
    for q in range(160):                                   # wheel speed targets rise slowly to 0.4 rad/s, front + / rear -
        w = min(0.4, 0.4 * q / 100); a[:, 4:8] = np.array([1, 1, -1, -1]) * w / 10; e.step(a)
        I = np.abs(s.i_motor) * e.i_gain[:, None] + noise.normal(0, .03, (N, 4)); F.append(eta * Ko * np.maximum(I - i0, 0) / s.r); Wh.append(np.abs(s.w))
    F = np.array(F); F = np.stack([np.convolve(F[:, i, j], np.ones(8) / 8, 'same') for i in range(N) for j in range(4)], 1).reshape(len(F), N, 4)
    W4 = 16.31 * 9.81 / 4; pk = np.minimum(F[20:, :, :2].mean(2).max(0), F[20:, :, 2:].mean(2).max(0)) / W4
    return mu, pk, np.hypot(*(s.pos - x0).T)
mu, z, d = probe(11); A = np.polyfit(z, mu, 1); mu2, z2, d2 = probe(777); est = np.clip(np.polyval(A, z2), .1, 1.1); err = est - mu2
th = 0.5; print(f'grip estimate, {N} unseen robots: mean abs error {np.abs(err).mean():.3f}, 90th percentile {np.quantile(np.abs(err),.9):.3f}, correlation {np.corrcoef(est,mu2)[0,1]:.3f}, fit {A.round(3)}; a constant guess would give {np.abs(mu2-mu.mean()).mean():.3f}')
print(f'slippery (<{th}) or not: right {((est<th)==(mu2<th)).mean():.0%}; robot moved {np.median(d2)*1000:.0f} mm (median) during the test')
for lo, hi in ((.2, .4), (.4, .6), (.6, .8), (.8, 1.0)): m = (mu2 >= lo) & (mu2 < hi); print(f'  true grip {lo}-{hi}: n {m.sum()}, mean estimate {est[m].mean():.2f}, mean abs error {np.abs(err[m]).mean():.3f}')
csv.writer(open(f'{out}/grip_sense.csv', 'w')).writerows([['true_grip', 'estimate', 'moved_m']] + [[round(float(q), 4) for q in l] for l in zip(mu2, est, d2)])
