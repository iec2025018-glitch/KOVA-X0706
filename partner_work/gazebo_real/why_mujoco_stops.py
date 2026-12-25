#!/usr/bin/env python3
"""Why does a jammed wheel stop the rover uphill in MuJoCo? 'Drives as normal', 14 or 8 degrees, one change at a time.
  why_mujoco_stops.py <kit> [slope deg] [robots] [cases, separated by ;]"""
import math, os, sys
kit = os.path.abspath(sys.argv[1]); DEG = float((sys.argv[2:3] or ['8'])[0]); N = int((sys.argv[3:4] or ['24'])[0]); os.environ['HOME'] = kit; os.nice(12); sys.path.insert(0, kit + '/fastsim/mujoco')
import numpy as np, tasks_env as T
T.YOS_TASKS = {}; ar = np.arange(N)
for name in ('as tested', 'no body levelling', 'grip 0.8', 'speed 0.2 straight', 'no motor limit', 'nominal robot', 'pyramid friction', 'pyramid friction, grip 0.8'):
    if len(sys.argv) > 4 and name not in sys.argv[4].split(';'): continue
    e = T.MultiTaskEnv(N, seed=2026, randomize=name != 'nominal robot', motor_class='m555', auto_reset=False, fixed=['slope'])
    def setup(i, h, mu): e._floor(i, x1=8.); T.M.set_gravity(e.sim, i, 0., math.radians(DEG)); e.goal[i] = (3., 0, 0)
    e._setup_slope = setup; e.reset(seed=2026); s = e.sim; bad = ar % 4; run = s._run
    if 'pyramid' in name:
        for m in s.models: m.opt.cone = 0          # as in Gazebo's DART: sideways and lengthways grip limited separately
    if 'grip 0.8' in name: [s.set_mu(i, .8) for i in ar]
    if name == 'no motor limit':
        for m in s.models: m.actuator_forcerange[s.a_drive] = (-9, 9); m.actuator_gainprm[s.a_drive, 0] *= 3; m.actuator_biasprm[s.a_drive, 2] *= 3
    on = [False]
    def wrap(lo, hi):
        if on[0]: s.fric[ar, bad] = 5.
        run(lo, hi)
    s._run = wrap; B = T.Baseline(e); o = e._obs(); alive = np.ones(N, bool); ok = np.zeros(N, bool); H = []
    for q in range(int(45 / e.control_dt)):
        if s.t[0] >= 2 and not on[0]:
            on[0] = True
            for i in ar: k = s.a_drive[bad[i]]; s.models[i].actuator_gainprm[k, 0] = 0; s.models[i].actuator_biasprm[k, :3] = 0
        a = B(o)
        if name in ('no body levelling', 'speed 0.2 straight'): a[:, 8:12] = 0
        if name == 'speed 0.2 straight': a[:, :4] = 0; a[:, 4:8] = .5
        o, r, d, info = e.step(a); nw = d & alive; ok |= nw & info['success']; alive &= ~d
        if 6 < s.t[0] < 8: H.append((s.w.copy(), s.i_motor.copy(), s.Fz.copy(), s.w_req.copy(), s.V[:, 0].copy(), s.delta.copy(), s.duty.copy(), s.yaw.copy()))
        if not alive.any(): break
    w, I, F, rq, V, dl, du, yaw = [np.mean([h[k] for h in H], 0) for k in range(8)]; g = np.ones((N, 4), bool); g[ar, bad] = False
    print(f'{DEG:.0f} deg, {name}: reached {ok.sum()}/{N}, per wheel {[int(ok[k::4].sum()) for k in range(4)]} | 4 to 6 s after the jam, good wheels: speed {w[g].mean():.1f} of {rq[g].mean():.1f} rad/s, current {np.abs(I[g]).mean():.1f} A, duty {du[g].mean():.2f}, body {V.mean():.2f} m/s, yaw {np.degrees(np.abs(yaw)).mean():.0f} deg, load on bad wheel {F[ar, bad].mean():.0f} N of {F.sum(1).mean():.0f}', flush=True)
