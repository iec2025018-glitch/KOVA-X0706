#!/usr/bin/env python3
"""Self-repair driving: one wheel's gearbox jams, or its motor goes dead. 'normal' drives on as before, 'adapt' uses the lifts to
take the weight off that wheel and steers with the others. Fault detection is NOT included: the rover is told which wheel failed.
  self_repair.py <kit> <out dir> [n] [seed]      goal 2.5 m ahead, reached within the env's own tolerance and time limit"""
import csv, math, os, sys
kit, out = map(os.path.abspath, sys.argv[1:3]); N = int((sys.argv[3:4] or ['100'])[0]); SEED = int((sys.argv[4:5] or ['777'])[0]); os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
import numpy as np, tasks_env as T
T.YOS_TASKS = {}; LAT, LON, DIA = [1, 0, 3, 2], [2, 3, 0, 1], [3, 2, 1, 0]; rows = []
for deg in (0, 8, 14):
    for fault in ('none', 'jammed', 'dead'):
        for ctrl in (('normal',) if fault == 'none' else ('normal', 'adapt')):
            e = T.MultiTaskEnv(N, seed=SEED, randomize=True, motor_class='m555', auto_reset=False, fixed=['slope'])
            def setup(i, h, mu, e=e, deg=deg): e._floor(i); T.M.set_gravity(e.sim, i, 0.0, math.radians(deg)); e.goal[i] = (2.5, 0.0, 0.0)
            e._setup_slope = setup; o = e.reset(seed=SEED); s = e.sim; bad = np.arange(N) % 4; ar = np.arange(N)
            if fault != 'none':
                for i in range(N): a_ = s.a_drive[bad[i]]; s.models[i].actuator_gainprm[a_, 0] = 0; s.models[i].actuator_biasprm[a_, :3] = 0
                run = s._run
                def wrap(lo, hi, run=run, s=s, bad=bad): 
                    if fault == 'jammed': s.fric[ar, bad] = 5.0
                    run(lo, hi)
                s._run = wrap
            B = T.Baseline(e); L = np.full((N, 4), 0.04)
            if ctrl == 'adapt':
                for i in range(N): w = bad[i]; L[i] = 0; L[i, LAT[w]] = L[i, LON[w]] = 0.05
            alive = np.ones(N, bool); ok = np.zeros(N, bool); tend = np.zeros(N); xm = np.zeros(N); E = np.zeros(N); mt = np.zeros(N)
            for q in range(int(40 / e.control_dt)):
                a = B(o)
                if ctrl == 'adapt':
                    a[:, 8:12] = (L - .04) / .04
                    if q * e.control_dt < 5: a[:, 4:8] = 0
                o, r, d, info = e.step(a); new = d & alive; ok |= new & info['success']; tend[new] = s.t[new]; xm[alive] = s.pos[alive, 0]; E[alive] = s.energy_j[alive]; mt[alive] = np.degrees(e._tilt()[alive]); alive &= ~d
                if not alive.any(): break
            print(f'slope {deg:2d} deg | {fault:6s} | {ctrl:6s} | reached {ok.sum()}/{N} | median time {np.median(tend[ok]) if ok.any() else float("nan"):.0f} s | median distance {np.median(xm):.2f} m | median energy {np.median(E[ok])/3600 if ok.any() else float("nan"):.3f} Wh', flush=True)
            rows += [[deg, fault, ctrl, i, int(bad[i]), int(ok[i]), round(float(tend[i]), 1), round(float(xm[i]), 3)] for i in range(N)]
csv.writer(open(f'{out}/self_repair.csv', 'w')).writerows([['slope_deg', 'fault', 'controller', 'episode', 'wheel', 'reached', 'time_s', 'x_m']] + rows)
