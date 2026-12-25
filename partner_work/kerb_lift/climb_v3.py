#!/usr/bin/env python3
"""One-wheel-at-a-time climb, v3: any wheel can lean first, a failed lift is retried with the lean-first sequence, and
several steps in a row can be climbed. True pose and kerb position are given (no sensors), 555 motor class only.
  climb_v3.py <kit> <out dir> <job> <kerb mm> <robots> <seed>
jobs: v2 (old gait) | v3 (retry) | v3all (lean first for every wheel + retry) | stairs (two steps, 1.0 m apart)
      v4 (retry with the same lifts) | v4wide (v4, 60 mm wider per side)
      nowidth_<mm per side> | noyaw | nolean        (v3 with one part changed, other settings kept)"""
import csv, json, math, os, sys
kit, out, job, HMM, NR, SEED = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2]), sys.argv[3], float(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6])
os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
import numpy as np, tasks_env as T
H = HMM / 1000; T.YOS_TASKS = {}; LAT, LON, DIA = [1, 0, 3, 2], [2, 3, 0, 1], [3, 2, 1, 0]
NS = 2 if job == 'stairs' else 1; EDGE = [0.75, 1.75][:NS]; TILT = math.radians(28)
class Steps(T.MultiTaskEnv):
    def _setup_steps(self, i, hard, mu):
        self._floor(i, x1=EDGE[0])
        for q in range(NS): self._box(i, 1 + q, EDGE[q], EDGE[q + 1] if q + 1 < NS else 6.0, -4.0, 4.0, H * (q + 1), zbot=-0.2, col='kerb')
        self.goal[i] = (3.0, 0, 0)
src = f'{os.path.dirname(os.path.abspath(__file__))}/results/v2_{min(60, max(40, int(HMM)))}.json'
P = np.array(json.load(open(src))['params']); ST = P[:12].reshape(4, 3); W, YAW, OV = P[12], math.radians(P[13]), P[14]
if job.startswith('nowidth_'): W = float(job.split('_')[1]) / 1000
if job == 'v4wide': W = 0.06
if job == 'noyaw': YAW = 0.0
LEANSET = {0, 1, 2, 3} if job == 'v3all' else set() if job == 'nolean' else {3}; RETRY = 0 if job in ('v2', 'nolean') else 2
e = Steps(NR, seed=SEED, randomize=True, motor_class='m555', auto_reset=False, fixed=['steps']); e.reset(seed=SEED); s = e.sim; r = s.r; n = NR
ph = np.zeros(n, int); sub = np.zeros(n, int); k = np.zeros(n, int); st_i = np.zeros(n, int); on = np.zeros((n, 4), bool); t0 = np.zeros(n); L = np.full((n, 4), .04)
goal = np.zeros((n, 4)); res = np.array([''] * n, object); peak = np.zeros(n); tend = np.zeros(n); tries = np.zeros(n, int); retries = np.zeros(n, int); steps_up = np.zeros(n, int)
def lean(i, w):
    l = goal[i].copy(); l[w] = .08; q = np.clip((.08 + l[DIA[w]] + H * (int(on[i, DIA[w]]) - int(on[i, LAT[w]]) - int(on[i, LON[w]]))) / 2, 0, .08); l[LAT[w]] = l[LON[w]] = q; return l
for _ in range(4600 * NS):
    x = s.xw[..., 0]; bot = s.xw[..., 2] - r; t = s.t; v = np.zeros(n); live = res == ''; peak = np.where(live, np.maximum(peak, e._tilt()), peak); ye = np.arctan2(np.sin(YAW - s.yaw), np.cos(YAW - s.yaw))
    for i in np.flatnonzero(live):
        w = min(k[i], 3); XK = EDGE[st_i[i]]; b = bot[i] - H * st_i[i]; el = t[i] - t0[i]
        if s.tipped[i] or peak[i] > TILT: res[i] = 'over 28 deg'
        elif ph[i] == 0:
            L[i] = np.where(on[i], 0.0, H if H <= .08 else .08)
            if el > 6 and abs(ye[i]) < 0.03: ph[i] = 1; t0[i] = t[i]
            elif el > 20: res[i] = 'did not turn'
        elif ph[i] == 1:
            v[i] = 0.05
            if x[i, w] >= XK - r - 0.012:
                ph[i] = 2; t0[i] = t[i]; tries[i] = 0; l = np.zeros(4); l[LAT[w]], l[LON[w]], l[DIA[w]] = ST[w]; goal[i] = l
                if w in LEANSET: L[i] = lean(i, w); sub[i] = 0
                else: L[i] = l; sub[i] = 2
            elif el > 40: res[i] = f'stalled before wheel {k[i]+1}'
        elif ph[i] == 2 and sub[i] == 0:
            if el > 7.5: sub[i] = 1; t0[i] = t[i]; L[i] = goal[i]; L[i, w] = .08
        elif ph[i] == 2 and sub[i] == 1:
            if el > 7.5: sub[i] = 2; t0[i] = t[i]; L[i] = goal[i]
        elif ph[i] == 2 and el > 8:
            if b[w] > H + 0.004: ph[i] = 3; t0[i] = t[i]
            elif tries[i] < RETRY:                      # not high enough: lean first, and ask for a little more each time
                tries[i] += 1; retries[i] += 1; d_ = 0 if job in ('v4', 'v4wide') else .006; goal[i, LAT[w]] = min(.08, goal[i, LAT[w]] + d_); goal[i, LON[w]] = min(.08, goal[i, LON[w]] + d_); goal[i, DIA[w]] = max(0, goal[i, DIA[w]] - d_)
                L[i] = lean(i, w); sub[i] = 0; t0[i] = t[i]
            else: res[i] = f'wheel {k[i]+1} not high enough'
        elif ph[i] == 3:
            v[i] = 0.04
            if x[i, w] >= XK + OV: ph[i] = 4; t0[i] = t[i]; on[i, w] = True; L[i] = np.where(on[i], 0.0, H)
            elif el > 15: res[i] = f'blocked carrying wheel {k[i]+1}'
        elif ph[i] == 4 and el > 7.5:
            if (b[on[i]] < H - 0.015).any(): res[i] = f'a wheel fell off after {k[i]+1}'
            else:
                k[i] += 1; ph[i] = 1; t0[i] = t[i]
                if k[i] == 4:
                    steps_up[i] += 1
                    if steps_up[i] == NS: res[i] = 'CLIMBED'
                    else: st_i[i] += 1; k[i] = 0; on[i] = False; ph[i] = 0
        if res[i]: tend[i] = t[i]
    if (res != '').all(): break
    c, sn = np.cos(s.yaw), np.sin(s.yaw); lv = res == ''; go = (v > 0) & lv; vv = np.where(go, v, 1e-3); wz = np.where(ph <= 1, np.clip(1.5 * ye, -0.4, 0.4), 0.0) * lv
    sa, sp = T.twist_to_modules(s, vv * c, -vv * sn, wz); a = np.zeros((n, T.ACT_DIM)); a[:, :4] = sa; a[:, 4:8] = np.where((go | ((ph == 0) & lv))[:, None], sp, 0.0)
    a[:, 8:12] = (L - 0.04) / 0.04; a[:, 12:14] = (W - 0.006) / 0.114; e.step(a)
res[res == ''] = 'time up'; ok = res == 'CLIMBED'; u, c = np.unique(res.astype(str), return_counts=True)
print(f'{job} {HMM:.0f} mm seed {SEED}: climbed {ok.sum()}/{n}, at least one step {(steps_up>0).sum()}, median time {np.median(tend[ok]) if ok.any() else float("nan"):.0f} s, retries {retries.sum()} |', dict(zip(u.tolist(), c.tolist())), flush=True)
with open(f'{out}/v3_{job}_{HMM:.0f}_s{SEED}.csv', 'w', newline='') as h: q = csv.writer(h); q.writerow(['episode', 'result', 'steps_up', 'wheels_up_last', 'retries', 'peak_tilt_deg', 'time_s']); q.writerows([i, res[i], int(steps_up[i]), int(k[i]), int(retries[i]), round(float(np.degrees(peak[i])), 1), round(float(tend[i]), 1)] for i in range(n))
