#!/usr/bin/env python3
"""Held-out motor evaluation (paper PLAN.md R1 / B4, B7), 24 Dec 2026. Does not touch ppo_masq.py.

    nice -n 19 ~/.venvs/masq_rl/bin/python eval_heldout.py --task slope [--n 1000] [--seed 20261225]

For each motor variant (exact motor_model.yaml constants, no unit spread; driver VNH5019, plus the 330 rpm with an
L298N) one batch of n envs, one episode each, on a held-out seed; payload / grip / eta x0.8-1.4 / c_rr / SoC /
latency / obs-noise DR stay on (rl_envs). The rng draws do not depend on the motor or on the policy, so scenario k
is the same for every policy AND every variant (paired tests). Policies:
  ppo_best    ~/rl_runs/<task>/best_policy.npz (numpy actor = best.pt)
  ppo_latest  ~/rl_runs/<task>/latest.pt
  heuristic   envs.heuristic (slope: switchback for a fixed ~4 deg grade)
  heur_motor  (slope) heuristic_motoraware.MotorAwareSlope: grade = 0.8 x climb_limit_from_motor (privileged)
  zero        zero twist
Out: heldout/heldout_<task>_<policy>.csv (one row per episode), heldout/heldout_<task>_summary.json (success with
Wilson 95 % CI, exact McNemar p of every policy vs ppo_best on the paired episodes, mean return / metric).
"""
import argparse
import csv
import hashlib
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rl_envs as R                                         # noqa: E402
import envs as E                                            # noqa: E402
from ppo_masq import Stack                                  # noqa: E402  (no torch at import)
import heuristic_motoraware as HM                           # noqa: E402

VARIANTS = [('gm37_555pm_12v_250rpm_enc', 'vnh5019'),       # new default, OUTSIDE the training range
            ('gm37_555pm_12v_160rpm_enc', 'vnh5019'),
            ('ga37_555_12v_200rpm_enc', 'vnh5019'),
            ('jgb37_520_12v_200rpm', 'vnh5019'),
            ('jgb37_520_12v_330rpm', 'vnh5019'),
            ('jgb37_520_12v_330rpm_eta06', 'vnh5019'),
            ('jgb37_520_12v_107rpm_enc', 'vnh5019'),
            ('jgb37_520_12v_330rpm', 'l298n')]


class NumpyActor:
    """pi: Linear-tanh-Linear-tanh-Linear on clip((x - mean) / sqrt(var + 1e-8), -10, 10)."""
    def __init__(self, W, mean, var):
        self.W = W; self.mean = np.asarray(mean, np.float64); self.sd = np.sqrt(np.asarray(var, np.float64) + 1e-8)
    @classmethod
    def from_npz(cls, path):
        z = np.load(path)
        W = [(z['pi_%d_weight' % k], z['pi_%d_bias' % k]) for k in (0, 2, 4)]
        return cls(W, z['obs_mean'], z['obs_var'])
    @classmethod
    def from_pt(cls, path):
        import torch
        torch.set_num_threads(1)
        d = torch.load(path, weights_only=False, map_location='cpu'); sd = d['model']
        W = [(sd['pi.%d.weight' % k].numpy(), sd['pi.%d.bias' % k].numpy()) for k in (0, 2, 4)]
        return cls(W, d['orms']['mean'], d['orms']['var']), dict(update=int(d['upd']), steps=int(d['steps']))
    def __call__(self, x):
        h = np.clip((x - self.mean) / self.sd, -10, 10)
        for k, (w, b) in enumerate(self.W):
            h = h @ w.T + b
            if k < 2: h = np.tanh(h)
        return h


def wilson(k, n, z=1.959964):
    if n == 0: return (float('nan'), float('nan'))
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def mcnemar_exact(a, b):
    """two-sided exact McNemar on paired bools: (n_a_only, n_b_only, p)."""
    a = np.asarray(a, bool); b = np.asarray(b, bool); n10 = int((a & ~b).sum()); n01 = int((~a & b).sum()); n = n10 + n01
    if n == 0: return n10, n01, 1.0
    k = min(n10, n01); p = 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return n10, n01, min(1.0, p)


def run(task, variant, driver, policy_name, policy, n, seed, smooth=0.0):
    env = R.TASKS[task](n_envs=n, randomize=True, seed=seed, motor_class='yaml:' + variant, auto_reset=False)
    env.driver_mode = driver; env.smooth = smooth
    obs = env.reset(seed=seed); s = env.sim
    if isinstance(policy, HM.MotorAwareSlope):
        policy.prepare(env); pol_fn = lambda env_, o, x_: policy(env_, o)
    else: pol_fn = policy
    dr = dict(eta_scale=s.eta_scale[:, 0].copy(), c_rr=s.c_rr[:, 0].copy(), payload=s.payload[:, 0].copy(),
              soc=s.soc[:, 0].copy(), latency=env.delay.copy())
    if task == 'slope':
        dr['mu'] = s.mu[:, 0].copy(); dr['angle_deg'] = np.degrees(env.angle).copy()
    else:
        t = s.terrain; dr['mu'] = t.mu_out[:, 0].copy(); dr['mu_patch'] = t.mu_in[:, 0].copy(); dr['patch_len'] = t.x1[:, 0].copy()
    dr['y0'] = s.pos[:, 1].copy(); dr['yaw0'] = s.yaw.copy()
    scen_hash = hashlib.md5(np.concatenate([v.astype(np.float64).ravel() for k, v in sorted(dr.items())]).tobytes()).hexdigest()[:12]
    st = Stack(n, obs.shape[1], 3); x = st.reset(obs)
    T = int(round(env.max_time / env.control_dt)) + 2
    alive = np.ones(n, bool); ret = np.zeros(n); succ = np.zeros(n, bool); tip = np.zeros(n, bool); tout = np.zeros(n, bool)
    length = np.zeros(n, int); metric = np.zeros(n); nonfinite = 0

    def met():
        if task == 'slope': return (s.pos[:, 0] - 1.0) / np.cos(env.angle)          # m up the board (true state)
        return np.abs(s.pos[:, 1])                                                   # final |y| (true state)
    for _ in range(T):
        a = np.clip(pol_fn(env, obs, x), -1, 1)
        obs, r, d, info = env.step(a)
        if not np.isfinite(obs).all(): nonfinite += 1; obs = np.nan_to_num(obs)
        ret += np.where(alive, r, 0.0); length += alive
        newly = d & alive
        if newly.any():
            succ[newly] = info['success'][newly]; tip[newly] = info['tipped'][newly]; tout[newly] = info['timeout'][newly]
            metric[newly] = met()[newly]; alive &= ~d
        x = st.step(obs, a, d)
        if not alive.any(): break
    if alive.any(): metric[alive] = met()[alive]
    return dict(success=succ, tipped=tip, timeout=tout, ret=ret, metric=metric, length=length, dr=dr,
                scen_hash=scen_hash, nonfinite=nonfinite)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', required=True, choices=['slope', 'slip'])
    ap.add_argument('--n', type=int, default=1000)
    ap.add_argument('--seed', type=int, default=20261225)
    ap.add_argument('--ckdir', default=os.path.expanduser('~/rl_runs'))
    ap.add_argument('--out', default=os.path.join(HERE, 'heldout'))
    ap.add_argument('--policies', default='')
    ap.add_argument('--extra', action='append', default=[], help='name=path.pt[@smooth]: score another checkpoint too (@0.7 = trained with action smoothing 0.7)')
    ap.add_argument('--cache', default=os.path.expanduser('~/rl_runs/heldout/cache'))
    ap.add_argument('--tuned', default=os.path.join(HERE, 'heldout', 'motoraware_tuned.json'))
    args = ap.parse_args()
    task = args.task; os.makedirs(args.out, exist_ok=True)
    log = lambda *a: print(time.strftime('%H:%M:%S'), *a, flush=True)
    ck = os.path.join(args.ckdir, task)
    best = NumpyActor.from_npz(os.path.join(ck, 'best_policy.npz'))
    latest, lmeta = NumpyActor.from_pt(os.path.join(ck, 'latest.pt'))
    _, bmeta = NumpyActor.from_pt(os.path.join(ck, 'best.pt'))
    ckinfo = dict(ppo_best='%s/best_policy.npz (= best.pt, update %d, %.1fM steps)' % (ck, bmeta['update'], bmeta['steps'] / 1e6),
                  ppo_latest='%s/latest.pt (update %d, %.1fM steps)' % (ck, lmeta['update'], lmeta['steps'] / 1e6),
                  heuristic='envs.heuristic', heur_motor='heuristic_motoraware.MotorAwareSlope(factor 0.8, v 0.3)',
                  heur_motor_v='heuristic_motoraware.MotorAwareSlope(factor 0.8, speed_opt)', zero='zero twist')
    pols = ['ppo_best', 'ppo_latest', 'heuristic'] + (['heur_motor', 'heur_motor_v'] if task == 'slope' else []) + ['zero']
    if lmeta['update'] == bmeta['update']:
        pols.remove('ppo_latest'); ckinfo['ppo_latest'] += ' = best.pt: not evaluated separately'
    extra = {}; smooth_of = {}
    for e in args.extra:
        nm, pth = e.split('=', 1); sm = 0.0
        if '@' in pth: pth, sm = pth.rsplit('@', 1); sm = float(sm)
        a_, m_ = NumpyActor.from_pt(pth); extra[nm] = a_; smooth_of[nm] = sm
        ckinfo[nm] = '%s (update %d, %.1fM steps%s)' % (pth, m_['update'], m_['steps'] / 1e6, ', action smoothing %.2f' % sm if sm else '')
        pols.insert(1, nm)
    tuned = json.load(open(args.tuned)) if (task == 'slope' and os.path.exists(args.tuned)) else None
    if tuned:
        pols.insert(pols.index('zero'), 'heur_motor_tuned')
        ckinfo['heur_motor_tuned'] = 'MotorAwareSlope, per-motor config from %s (validation seed %s)' % (args.tuned, tuned.get('seed'))
    if args.policies: pols = [p for p in pols if p in args.policies.split(',')]
    def write_outputs(res):
        # ---- per-episode CSVs ----
        drk = sorted(next(iter(res.values()))['dr'].keys())
        for pn in pols:
            with open(os.path.join(args.out, 'heldout_%s_%s.csv' % (task, pn)), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['task', 'policy', 'checkpoint', 'variant', 'driver', 'scenario_idx', 'seed', 'success', 'tipped',
                            'timeout', 'return', 'metric', 'length'] + drk + (['grade_limit_deg', 'speed'] if pn.startswith('heur_motor') else []))
                for (variant, driver, p), r in res.items():
                    if p != pn or 'success' not in r: continue
                    for i in range(args.n):
                        row = [task, pn, ckinfo[pn].split(' ')[0], variant, driver, i, args.seed, int(r['success'][i]),
                               int(r['tipped'][i]), int(r['timeout'][i]), round(float(r['ret'][i]), 4),
                               round(float(r['metric'][i]), 4), int(r['length'][i])] + \
                              [round(float(r['dr'][k][i]), 5) for k in drk]
                        if pn.startswith('heur_motor'): row += [round(float(r['grade_limit_deg'][i]), 3), float(r['speed'][i])]
                        w.writerow(row)
        # ---- summary ----
        summ = dict(task=task, n=args.n, seed=args.seed, checkpoints=ckinfo, wall_s=round(time.time() - t00, 1), variants_done=len({(k[0], k[1]) for k in res}), variants_total=len(VARIANTS),
                    metric='m up the board at episode end' if task == 'slope' else 'final |y| (m)',
                    training_motor_range='m330 / m107enc / m555 150-220 rpm, 3.3-8.0 kg.cm, 3.0-4.5 A (rl_envs.motor_spec)',
                    rows=[])
        for variant, driver in [vd for vd in VARIANTS if all((vd[0], vd[1], p) in res for p in pols)]:
            ref = res.get((variant, driver, 'ppo_best'))
            hashes = {res[(variant, driver, p)]['scen_hash'] for p in pols}
            for pn in pols:
                r = res[(variant, driver, pn)]; k = int(r['success'].sum())
                row = dict(variant=variant, driver=driver, policy=pn, success=round(k / args.n, 4),
                           wilson95=[round(v, 4) for v in wilson(k, args.n)], ret=round(float(r['ret'].mean()), 3),
                           metric=round(float(r['metric'].mean()), 4), tipped=round(float(r['tipped'].mean()), 4),
                           timeout=round(float(r['timeout'].mean()), 4), paired_ok=len(hashes) == 1, nonfinite=r['nonfinite'])
                if task == 'slope':
                    ang = r['dr']['angle_deg']
                    for lo, hi in ((3, 6), (6, 9), (9, 12.01)):
                        mm = (ang >= lo) & (ang < hi); row['succ_%d_%ddeg' % (lo, int(hi))] = round(float(r['success'][mm].mean()), 4)
                if ref is not None and pn != 'ppo_best':
                    n10, n01, p = mcnemar_exact(ref['success'], r['success'])
                    row['mcnemar_vs_ppo_best'] = dict(ppo_only=n10, this_only=n01, p=float('%.3g' % p))
                if pn.startswith('heur_motor'):
                    row['grade_limit_deg_mean'] = round(float(r['grade_limit_deg'].mean()), 2); row['speed_mean'] = round(float(r['speed'].mean()), 3)
                summ['rows'].append(row)
        json.dump(summ, open(os.path.join(args.out, 'heldout_%s_summary.json' % task), 'w'), indent=1)

    res = {}; t00 = time.time()
    cdir = '%s_%s_s%d_n%d' % (args.cache, task, args.seed, args.n); os.makedirs(cdir, exist_ok=True)
    tag_of = dict(ppo_best='u%d' % bmeta['update'], ppo_latest='u%d' % lmeta['update'])

    def save_r(path, r):
        flat = {k: v for k, v in r.items() if k != 'dr'}; flat.update({'dr__' + k: v for k, v in r['dr'].items()})
        np.savez(path + '.tmp.npz', **{k: np.asarray(v) for k, v in flat.items()}); os.replace(path + '.tmp.npz', path)

    def load_r(path):
        z = np.load(path); r = {}; dr = {}
        for k in z.files:
            if k.startswith('dr__'): dr[k[4:]] = z[k]
            else: r[k] = z[k] if z[k].ndim else z[k].item()
        r['dr'] = dr; return r
    for variant, driver in VARIANTS:
        for pn in pols:
            cfgt = None; tag = tag_of.get(pn, ckinfo.get(pn, '').split(' ')[0].replace('/', '_')[-60:] + ('_sm%g' % smooth_of[pn] if smooth_of.get(pn) else '') if pn in extra else pn)
            if pn == 'heur_motor_tuned':
                cfgt = tuned['best']['%s|%s' % (variant, driver)]
                tag = 'f%.2f_c%d_v%d' % (cfgt['factor'], cfgt['crr_sub'], cfgt['speed_opt'])
            cpath = os.path.join(cdir, '%s__%s__%s__%s.npz' % (variant, driver, pn, tag))
            if os.path.exists(cpath):
                res[(variant, driver, pn)] = r = load_r(cpath); log('cached', variant, driver, pn, tag); continue
            hm = None
            if pn == 'ppo_best': pol = lambda env, o, x: best(x)
            elif pn == 'ppo_latest': pol = lambda env, o, x: latest(x)
            elif pn in extra: pol = (lambda a_: (lambda env, o, x: a_(x)))(extra[pn])
            elif pn == 'heuristic': pol = lambda env, o, x: E.heuristic(env, o)
            elif pn == 'zero': pol = lambda env, o, x: np.zeros((env.N, 3))
            elif pn == 'heur_motor_tuned':
                hm = HM.MotorAwareSlope(variant, driver, factor=cfgt['factor'], speed_opt=bool(cfgt['speed_opt']),
                                        crr_sub=bool(cfgt['crr_sub'])); pol = hm
            else: hm = HM.MotorAwareSlope(variant, driver, speed_opt=(pn == 'heur_motor_v')); pol = hm
            t0 = time.time()
            r = run(task, variant, driver, pn, pol, args.n, args.seed, smooth_of.get(pn, 0.0))
            if hm is not None: r['grade_limit_deg'] = np.degrees(hm.limit); r['speed'] = hm.speed.copy()
            save_r(cpath, r); res[(variant, driver, pn)] = r
            log('%s %-28s %-7s %-16s succ %.3f ret %7.2f metric %.3f  scen %s  %.0fs' % (
                task, variant, driver, pn, r['success'].mean(), r['ret'].mean(), r['metric'].mean(), r['scen_hash'], time.time() - t0))
        write_outputs(res)
    log('done %.0f s' % (time.time() - t00))



if __name__ == '__main__':
    main()
