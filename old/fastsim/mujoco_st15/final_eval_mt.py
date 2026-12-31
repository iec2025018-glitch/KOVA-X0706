#!/usr/bin/env python3
"""Held-out final evaluation (paper PLAN.md 5, R3 (a)): 200 episodes per task on seed 4242, PPO policy AND scripted
baseline, per-episode CSV rows stamped with the code version (sha1 of masq_mj.py + tasks_env.py + ppo_mt.py).

Episode set per task = tasks_env.evaluate's fixed set: full difficulty range, motors cycled 555-weighted
(555, 555, 330, 555, 555, 107enc ...), ditch widths spread evenly over 80-250 mm, every second slope / side / steps
episode on a real Yosemite ground patch.

    python final_eval_mt.py [--policy rl_runs/mt/best_policy.npz] [--n 200] [--procs 4]
-> fastsim/rl/mt_final_episodes.csv + mt_final_summary.json
"""
import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); FS = os.path.dirname(HERE); ROOT = os.path.dirname(FS)
sys.path.insert(0, HERE)


def code_hash():
    return hashlib.sha1(b''.join(open(os.path.join(HERE, f), 'rb').read() for f in ('masq_mj.py', 'tasks_env.py', 'ppo_mt.py'))).hexdigest()[:10]


def job(arg):
    task, ctrl, policy, n, seed = arg
    if os.name == 'nt':
        import ctypes; ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)
    import tasks_env as T
    import masq_mj as M
    motors = (['m555', 'm555', 'm330', 'm555', 'm555', 'm107enc'] * n)[:n]
    env = T.MultiTaskEnv(n, seed=seed, randomize=True, motor_class=motors, auto_reset=False, fixed=[task])
    obs = env.reset(seed=seed)
    meta = dict(motor=[T.MOTOR_CLASSES[k] for k in env.motor_id], yos=env.on_yos.copy(), hard=env.hard.copy(),
                ditch_w=env.ditch_w.copy(), depth=env.depth.copy(),
                patch=[(str(T.YOS['cls'][k]) + ' %.1f deg' % T.YOS['grade'][k]) if k >= 0 else '' for k in env.yos_k])
    if ctrl == 'baseline':
        bl = T.Baseline(env); pol = lambda o: bl(o)
    else:
        P = M.NpzPolicy(policy); st = {'prev': obs.copy(), 'a': np.zeros((n, T.ACT_DIM))}
        def pol(o):
            a = P(np.concatenate([o, st['prev'], st['a']], 1)); st['prev'] = o; st['a'] = a
            return a
    alive = np.ones(n, bool); res = np.array(['timeout'] * n, dtype=object); tend = np.zeros(n); ret = np.zeros(n)
    for _ in range(int(T.MAX_T[task] / env.control_dt) + 3):
        obs, r, d, info = env.step(pol(obs))
        ret += np.where(alive, r, 0.0); new = d & alive
        res[new & info['success']] = 'success'; res[new & info['tipped']] = 'tipped'; tend[new] = env.sim.t[new]
        alive &= ~d
        if not alive.any(): break
    tend[alive] = env.sim.t[alive]
    return [dict(task=task, controller=ctrl, episode=i, seed=seed, motor=meta['motor'][i], yosemite=int(meta['yos'][i]),
                 patch=meta['patch'][i], difficulty=round(float(meta['hard'][i]), 3),
                 ditch_width_mm=round(1000 * float(meta['ditch_w'][i]), 1) if task == 'ditch' else '',
                 depth_mm=round(1000 * float(meta['depth'][i]), 1) if task in ('ditch', 'stuck') else '',
                 outcome=res[i], success=int(res[i] == 'success'), time_s=round(float(tend[i]), 2), ret=round(float(ret[i]), 3))
            for i in range(n)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', default=os.path.join(ROOT, 'rl_runs', 'mt', 'best_policy.npz'))
    ap.add_argument('--n', type=int, default=200); ap.add_argument('--seed', type=int, default=4242); ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--out', default=os.path.join(FS, 'rl')); ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    import tasks_env as T
    fs = os.path.join(a.out, 'mt_final_summary.json')
    if os.path.exists(fs) and os.path.exists(a.policy) and os.path.getmtime(fs) > os.path.getmtime(a.policy) and '--force' not in sys.argv:
        print('final evaluation already done for this policy (%s); --force to redo' % fs); return
    code = code_hash(); ctrls = ['baseline'] + (['ppo'] if os.path.exists(a.policy) else [])
    jobs = [(t, c, a.policy, a.n, a.seed) for t in T.ACTIVE for c in ctrls]
    print('final eval: %d jobs (%s x %s), %d episodes each, seed %d, code %s' % (len(jobs), T.ACTIVE, ctrls, a.n, a.seed, code), flush=True)
    t0 = time.time(); rows = []
    with mp.get_context('spawn').Pool(a.procs) as pool:
        for r in pool.imap_unordered(job, jobs):
            rows += r; s_ = np.mean([x['success'] for x in r])
            print('%s  %-6s %-8s success %.3f  (%.0f s)' % (time.strftime('%H:%M:%S'), r[0]['task'], r[0]['controller'], s_, time.time() - t0), flush=True)
    for r in rows: r['code'] = code
    os.makedirs(a.out, exist_ok=True)
    f = os.path.join(a.out, 'mt_final_episodes.csv')
    with open(f, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    summ = dict(code=code, seed=a.seed, n=a.n, policy=a.policy if 'ppo' in ctrls else None, created=time.strftime('%Y-%m-%d %H:%M:%S'))
    for t in T.ACTIVE:
        for c in ctrls:
            R = [r for r in rows if r['task'] == t and r['controller'] == c]
            d = dict(success=float(np.mean([r['success'] for r in R])), tipped=float(np.mean([r['outcome'] == 'tipped' for r in R])))
            for mc in ('m555', 'm330', 'm107enc'):
                Rm = [r for r in R if r['motor'] == mc]
                if Rm: d['succ_' + mc] = float(np.mean([r['success'] for r in Rm]))
            if t in T.YOS_TASKS:
                d['succ_yosemite'] = float(np.mean([r['success'] for r in R if r['yosemite']]))
                d['succ_synthetic'] = float(np.mean([r['success'] for r in R if not r['yosemite']]))
            if t == 'ditch':
                ok = [r['ditch_width_mm'] for r in R if r['success'] and r['motor'] == 'm555']
                d['widest_crossed_mm_m555'] = max(ok) if ok else 0.0
            summ['%s_%s' % (t, c)] = d
    json.dump(summ, open(os.path.join(a.out, 'mt_final_summary.json'), 'w'), indent=1)
    print(json.dumps(summ, indent=1), flush=True)


if __name__ == '__main__':
    main()
