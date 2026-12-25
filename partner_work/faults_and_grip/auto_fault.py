#!/usr/bin/env python3
"""The rover notices a jammed or dead wheel by itself, then takes weight off it with the lifts and drives on.
  auto_fault.py <kit> <out dir> [n] [seed]
Detection uses the rules and thresholds of the project's own ros2_ws/.../fault_detector.py (jammed: < 25 % of the requested speed while the others follow, current
> 0.3 A; dead: driven but < 0.03 A), read from encoders and noisy motor current at 20 Hz. New here: slower confirmation (0.6 s), no verdict while the rover is slowing down, and the lift posture afterwards.
The fault starts at a random moment, 1 to 4 s after the start. 'normal' ignores the fault, 'auto' detects and adapts. Heading and goal use the true pose, as in the scripted controller."""
import csv, math, os, sys
kit, out = map(os.path.abspath, sys.argv[1:3]); N = int((sys.argv[3:4] or ['60'])[0]); SEED = int((sys.argv[4:5] or ['777'])[0]); os.environ['HOME'] = kit; os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
import numpy as np, tasks_env as T
ONLY = [q for q in os.environ.get('ONLY', '').split(',') if q]; MED = float(os.environ.get('MED', .3))      # ONLY=8:jammed:auto runs one case; MED = how fast the other wheels must turn (the project's detector uses 0.6, which misses many jams uphill)
T.YOS_TASKS = {}; LAT, LON, DIA = [1, 0, 3, 2], [2, 3, 0, 1], [3, 2, 1, 0]; rows = []; ar = np.arange(N)
for deg in (0, 8, 14):
    for fault in ('none', 'jammed', 'dead'):
        for ctrl in ('normal', 'auto'):
            if ONLY and f'{deg}:{fault}:{ctrl}' not in ONLY: continue
            e = T.MultiTaskEnv(N, seed=SEED, randomize=True, motor_class='m555', auto_reset=False, fixed=['slope'])
            def setup(i, h, mu, e=e, deg=deg): e._floor(i, x1=8.); T.M.set_gravity(e.sim, i, 0.0, math.radians(deg)); e.goal[i] = (3.0, 0.0, 0.0)
            e._setup_slope = setup; e.reset(seed=SEED); s = e.sim; bad = ar % 4; rng = np.random.default_rng(SEED + 1); t0 = rng.uniform(1, 4, N); on = np.zeros(N, bool); run = s._run
            def wrap(lo, hi, run=run, s=s, on=on, bad=bad):
                if fault == 'jammed': s.fric[ar[on], bad[on]] = 5.0
                run(lo, hi)
            s._run = wrap; B = T.Baseline(e); o = e._obs(); L = np.full((N, 4), .04); found = np.full(N, -1); kind = np.array([''] * N, object); tf = np.full(N, np.nan); cj = np.zeros((N, 4)); cd = np.zeros((N, 4)); hist = []
            alive = np.ones(N, bool); ok = np.zeros(N, bool); tend = np.zeros(N); a = np.zeros((N, T.ACT_DIM))
            for q in range(int(45 / e.control_dt)):
                new = (s.t >= t0) & ~on & (fault != 'none')
                for i in np.flatnonzero(new): k = s.a_drive[bad[i]]; s.models[i].actuator_gainprm[k, 0] = 0; s.models[i].actuator_biasprm[k, :3] = 0
                on |= new
                # measured: encoder speed, current (0 for a dead driver channel; a jammed motor draws its stall current)
                I = np.abs(s.i_motor).copy(); I[ar[on], bad[on]] = 0. if fault == 'dead' else 3.0
                Im = np.maximum(I * e.i_gain[:, None] + rng.normal(0, .01, I.shape), 0); w = s.w + rng.normal(0, .05, s.w.shape); rq = s.w_req; drv = np.abs(rq) > 2.0; ratio = np.where(drv, w / np.where(drv, rq, 1), 1.)
                med = np.median(ratio, 1, keepdims=True); jam = drv & (ratio < .25) & (med > MED) & (Im > .3); hist.append(np.abs(rq)); slowing = np.abs(rq) < hist[max(0, len(hist) - 11)] - .05; dead = drv & (Im < .03) & (np.abs(rq) > np.abs(w) - .3) & ~slowing
                cj = np.where(jam, cj + 1, 0); cd = np.where(dead, cd + 1, 0); hit = np.maximum(cj, cd) >= 12
                for i in np.flatnonzero(hit.any(1) & (found < 0) & alive): found[i] = int(np.argmax(np.maximum(cj, cd)[i])); os.environ.get('DBG') and not on[i] and print('false', i, round(float(s.t[i]), 2), 'x', round(float(s.pos[i, 0]), 2), 'cur', Im[i].round(2), 'req', rq[i].round(1), 'w', w[i].round(1)); kind[i] = 'jammed' if cj[i, found[i]] >= 12 else 'dead'; tf[i] = s.t[i]
                a = B(o)
                if ctrl == 'auto':
                    for i in np.flatnonzero(found >= 0):
                        w_ = found[i]; L[i] = 0; L[i, LAT[w_]] = L[i, LON[w_]] = .05
                        if s.t[i] - tf[i] < 4.5: a[i, 4:8] = 0
                    a[:, 8:12] = (L - .04) / .04
                o, r, d, info = e.step(a); nw = d & alive; ok |= nw & info['success']; tend[nw] = s.t[nw]; alive &= ~d
                if not alive.any(): break
            started = on if fault != 'none' else np.zeros(N, bool); right = started & (found == bad) & (kind == fault); lat = (tf - t0)[right]; false = (found >= 0) & ~right
            print(f'slope {deg:2d} | fault {fault:6s} | {ctrl:6s} | reached {ok.sum()}/{N} | fault happened {started.sum()}, found the right wheel and type {right.sum()}, false alarms {false.sum()}, median delay {np.median(lat) if len(lat) else float("nan"):.1f} s', flush=True)
            rows += [[deg, fault, ctrl, i, int(bad[i]), int(ok[i]), int(right[i]), int(false[i]), round(float(tf[i] - t0[i]), 2)] for i in range(N)]
csv.writer(open(f'{out}/auto_fault{os.environ.get("TAG", "")}.csv', 'w', newline='')).writerows([['slope_deg', 'fault', 'controller', 'episode', 'wheel', 'reached', 'detected_right', 'false_alarm', 'delay_s']] + rows)
