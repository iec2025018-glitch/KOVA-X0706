#!/usr/bin/env python3
"""Resumable eval runner (same scenario sets as final_eval_mt.py: one env of n episodes per task and seed).
  run_jobs.py --kit <kit dir> --out <dir> [--set tilt|kerb|both] [--n 100] [--seed 777] [--procs 8]
tilt: 5 tasks x (scripted, mt, mt_fixtip) x robot tilt limit off / on (28 deg).
kerb: a full-width kerb of fixed height 40..80 mm, no rocks, no Yosemite patches; scripted, mt, mt_fixtip; limit off.
One CSV per job; finished jobs are skipped. On battery below 15 % it waits for the charger."""
import argparse, csv, glob, multiprocessing as mp, os, sys, time


def power_ok():
    try:
        on = any(open(f).read().strip() == '1' for f in glob.glob('/sys/class/power_supply/*/online'))
        return on or min(int(open(f).read()) for f in glob.glob('/sys/class/power_supply/BAT*/capacity')) >= 15
    except (OSError, ValueError): return True


def job(a):
    kind, task, ctrl, x, n, seed, kit, out = a
    f = os.path.join(out, f'{kind}_{task}_{ctrl}_{x}_s{seed}_n{n}.csv')
    if os.path.exists(f): return f, 0.0
    while not power_ok(): time.sleep(30)
    os.nice(10); t0 = time.time(); sys.path.insert(0, os.path.join(kit, 'fastsim', 'mujoco'))
    import numpy as np, tasks_env as T, masq_mj as M
    motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]; cls = T.MultiTaskEnv
    if kind == 'kerb':
        T.YOS_TASKS = {k: v for k, v in T.YOS_TASKS.items() if k != 'steps'}
        class cls(T.MultiTaskEnv):
            def _setup_steps(self, i, hard, mu):
                xk = self.rng.uniform(0.45, 0.7); self._floor(i, x1=xk)
                self._box(i, 1, xk, 6.0, -4.0, 4.0, x / 1000.0, col='kerb'); self.goal[i] = (2.0, 0.0, 0.0)
    e = cls(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task],
            tilt_fail_deg=float(x) if kind == 'tilt' else 0.0, tilt_redraw=False)
    o = e.reset(seed=seed); meta = (e.motor_id.copy(), e.on_yos.copy(), e.hard.copy(), e.tilt0.copy())
    if ctrl == 'scripted': bl = T.Baseline(e); pol = bl
    else:
        P = M.NpzPolicy(os.path.join(kit, 'rl_runs', ctrl, 'best_policy.npz')); st = [o.copy(), np.zeros((n, T.ACT_DIM))]
        def pol(o):
            act = P(np.concatenate([o, st[0], st[1]], 1)); st[0] = o; st[1] = act; return act
    alive = np.ones(n, bool); res = np.array(['timeout'] * n, object); tend = np.zeros(n); mt = np.zeros(n); xmax = np.full(n, -9.0)
    for _ in range(int(T.MAX_T[task] / e.control_dt) + 3):
        o, r, d, info = e.step(pol(o)); new = d & alive
        mt[alive] = info['max_tilt'][alive]; xmax[alive] = np.maximum(xmax, e.sim.pos[:, 0])[alive]
        res[new & info['success']] = 'success'; res[new & info['tipped']] = 'tipped'; res[new & info['over_tilt']] = 'over_tilt'
        tend[new] = e.sim.t[new]; alive &= ~d
        if not alive.any(): break
    tend[alive] = e.sim.t[alive]
    R = [dict(kind=kind, task=task, controller=ctrl, setting=x, seed=seed, episode=i, motor=T.MOTOR_CLASSES[meta[0][i]], yosemite=int(meta[1][i]),
              difficulty=round(float(meta[2][i]), 3), start_tilt_deg=round(float(np.degrees(meta[3][i])), 2), max_tilt_deg=round(float(np.degrees(mt[i])), 2),
              max_x_m=round(float(xmax[i]), 3), outcome=res[i], time_s=round(float(tend[i]), 2)) for i in range(n)]
    with open(f + '.tmp', 'w', newline='') as h: w = csv.DictWriter(h, list(R[0])); w.writeheader(); w.writerows(R)
    os.replace(f + '.tmp', f); return f, time.time() - t0


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--kit', required=True); p.add_argument('--out', required=True)
    p.add_argument('--set', default='both'); p.add_argument('--n', type=int, default=100); p.add_argument('--seed', type=int, default=777)
    p.add_argument('--procs', type=int, default=8); a = p.parse_args(); os.makedirs(a.out, exist_ok=True)
    C = ('scripted', 'mt', 'mt_fixtip'); J = []
    if a.set in ('kerb', 'both'): J += [('kerb', 'steps', c, h) for h in (80, 70, 60, 50, 40) for c in C]
    if a.set in ('tilt', 'both'): J += [('tilt', t, c, x) for t in ('stuck', 'ditch', 'slope', 'side', 'steps') for c in C for x in (0, 28)]
    J = [j + (a.n, a.seed, os.path.abspath(a.kit), os.path.abspath(a.out)) for j in J]; t0 = time.time()
    with mp.get_context('spawn').Pool(a.procs, maxtasksperchild=1) as pool:
        for k, (f, s) in enumerate(pool.imap_unordered(job, J), 1): print(time.strftime('%H:%M:%S'), f'{k}/{len(J)}', os.path.basename(f), f'{s:.0f} s', flush=True)
    print('ALL DONE %.0f s' % (time.time() - t0), flush=True)
