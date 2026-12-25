#!/usr/bin/env python3
"""AI designs the body: evolutionary search over wheel radius, wheelbase, driving width and driving height.
  design_search.py <kit> <out dir> [generations] [population] [processes]
Each design drives normally (scripted controller) over kerbs, side slopes and flat ground. Score = share of tests passed - size and energy costs.
Bigger wheels are heavier here (mass ~ radius squared). NOT modelled: room for the wheel in the CAD, arm bending, cost."""
import csv, json, math, multiprocessing as mp, os, sys, time
KB = (.02, .03, .04, .05, .06); SD = (20., 26., 32.); NT = len(KB) + len(SD) + 1; MO = 2; n = NT * MO
LO = (.030, .240, -.100, .0); HI = (.060, .400, .108, .08); NOW = (.040, .281, 0.0, .04); E = {}
def init(kit):
    global np, T, mujoco; os.nice(12); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco')); import numpy as np, tasks_env as T, mujoco; T.YOS_TASKS = {}
def env():
    if 'e' in E: return E['e']
    e = T.MultiTaskEnv(n, seed=1, randomize=True, motor_class='m555', auto_reset=False, fixed=['steps'] * len(KB) + ['side'] * len(SD) + ['slope'])
    def kerb(i, h, mu): x = .6; e._floor(i, x1=x); e._box(i, 1, x, 6., -4., 4., KB[i % NT], col='kerb'); e.goal[i] = (2., 0, 0)
    def side(i, h, mu): e._floor(i); T.M.set_gravity(e.sim, i, math.radians(SD[i % NT - len(KB)]) * (1 if i < NT else -1), 0.); e.goal[i] = (2.5, 0, 0)
    def flat(i, h, mu): e._floor(i); e.goal[i] = (2.5, 0, 0)
    e._setup_steps, e._setup_side, e._setup_slope = kerb, side, flat; s = e.sim; m = s.m0
    E.update(e=e, g=[g for g in range(m.ngeom) if m.geom_bodyid[g] in s.b_wheel and m.geom_contype[g] > 0], gs=m.geom_size.copy(), bp=m.body_pos.copy(), bm=m.body_mass.copy(), bi=m.body_inertia.copy(), ss=m.site_size.copy(),
             lb=[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, c + '_lift_joint')])) for c in T.M.C], Lh=s.Lh, r=s.r); return e
def score(a):
    x, seed = a; r, wb, wd, lf = x; e = env(); s = e.sim; q = r / E['r']; dx = wb / 2 - E['Lh']
    for m in s.models:
        for g in E['g']: m.geom_size[g] = E['gs'][g]; m.geom_size[g, 0] *= q; m.geom_rbound[g] = math.hypot(*m.geom_size[g, :2]) * 1.01; m.geom_aabb[g, 3:] = m.geom_rbound[g]
        for j, b in enumerate(s.b_wheel): m.body_mass[b] = E['bm'][b] * q ** 2; m.body_inertia[b] = E['bi'][b] * q ** 4
        for j, b in enumerate(E['lb']): m.body_pos[b, 0] = E['bp'][b, 0] + (dx if j < 2 else -dx)
        m.site_size[:] = E['ss']; m.site_size[[k for k in range(m.nsite) if m.site_bodyid[k] in s.b_wheel], 0] = r + .012
    s.r = r; s.Lh = wb / 2; o = e.reset(seed=seed); B = T.Baseline(e); alive = np.ones(n, bool); ok = np.zeros(n, bool); En = np.zeros(n)
    for k in range(int(25 / e.control_dt)):
        c = B(o); c[:, 8:12] = (lf - .04) / .04; c[:, 12:14] = (wd - .006) / .114; o, _, d, inf = e.step(c); new = d & alive; ok |= new & inf['success']; En[alive] = s.energy_j[alive]; alive &= ~d
        if not alive.any(): break
    ok = ok.reshape(MO, NT); K = ok[:, :len(KB)].mean(); S = ok[:, len(KB):-1].mean(); wh = float(En.reshape(MO, NT)[:, -1].mean() / 3600 / 2.5)
    track = .476 + 2 * wd; J = .5 * K + .5 * S - .15 * (track * (wb + 2 * r)) / (.476 * .361) * .5 - 2 * wh + (0 if ok[:, -1].all() else -.5)
    return J, float(K), float(S), wh, ok.sum(0).tolist()
if __name__ == '__main__':
    kit, out = map(os.path.abspath, sys.argv[1:3]); G, Pn, pr = [int(v) for v in (sys.argv[3:6] + ['8', '24', '4'][len(sys.argv[3:6]):])]
    import numpy as np; rng = np.random.default_rng(1); lo, hi = np.array(LO), np.array(HI); mu = np.array(NOW); sd = (hi - lo) * .3; best = (-9, None); log = []; t0 = time.time()
    with mp.get_context('spawn').Pool(pr, initializer=init, initargs=(kit,)) as pool:
        for g in range(G):
            P = np.clip(mu + sd * rng.standard_normal((Pn, 4)), lo, hi); P[0] = NOW if g == 0 else best[1]; R = pool.map(score, [(tuple(p), 100 + g) for p in P], chunksize=1); J = np.array([v[0] for v in R]); o = np.argsort(-J); el = P[o[:6]]
            mu = .2 * mu + .8 * el.mean(0); sd = np.maximum(.2 * sd + .8 * el.std(0), (hi - lo) * .03); best = (J[o[0]], P[o[0]].copy()); log += [[g, *p.round(4), *[round(float(v), 4) for v in q[:4]]] for p, q in zip(P, R)]
            print(time.strftime('%H:%M:%S'), f'gen {g+1}/{G} best score {best[0]:.3f} design {best[1].round(3)} mean {mu.round(3)} {time.time()-t0:.0f} s', flush=True)
            json.dump(dict(mean=mu.tolist(), best=best[1].tolist()), open(f'{out}/design.json', 'w'))
        D = {'today': NOW, 'found': tuple(np.clip(mu, lo, hi)), 'today, bigger wheels only': (mu[0],) + NOW[1:], 'found, today\'s wheels': (NOW[0],) + tuple(mu[1:])}; SE = range(9000, 9010)
        R = pool.map(score, [(tuple(map(float, d)), k) for d in D.values() for k in SE], chunksize=1)
    for j, (nm, d) in enumerate(D.items()):
        q = R[j * 10:j * 10 + 10]; print(f'CHECK {nm}: wheel radius {d[0]*1000:.0f} mm, wheelbase {d[1]*1000:.0f}, track {476+2000*d[2]:.0f}, lift {d[3]*1000:.0f} | score {np.mean([v[0] for v in q]):.3f} | {np.mean([v[3] for v in q]):.4f} Wh/m | passed of 20 each: kerb 20-60 mm {np.sum([v[4] for v in q],0)[:5].tolist()}, side 20/26/32 deg {np.sum([v[4] for v in q],0)[5:8].tolist()}, flat {np.sum([v[4] for v in q],0)[8]}', flush=True)
    csv.writer(open(f'{out}/designs.csv', 'w')).writerows([['generation', 'wheel_radius_m', 'wheelbase_m', 'width_per_side_m', 'lift_m', 'score', 'kerb_pass', 'side_pass', 'wh_per_m']] + log)
