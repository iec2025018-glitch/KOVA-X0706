#!/usr/bin/env python3
"""Tune the motor-aware slope baseline on a VALIDATION seed set (never the held-out seed 20261225), 25 Dec 2026.

    nice -n 19 ~/.venvs/masq_rl/bin/python sweep_motoraware.py [--n 300] [--seed 777]

Grid: factor {0.8, 1.0, 1.2, 1.5} x rolling-resistance subtraction {on, off} x speed {fixed 0.3 m/s, speed_opt}
= 16 configs, for every (variant, driver) of eval_heldout.VARIANTS. Best per motor = highest validation success
(ties: higher mean return). Out: heldout/sweep_motoraware_val.csv (one row per config x motor),
heldout/motoraware_tuned.json (best config per motor; eval_heldout.py scores it as 'heur_motor_tuned').
Incremental: finished (config, motor) cells are cached in ~/rl_runs/heldout/sweep_cache_s<seed>_n<n>.json.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval_heldout as EH                                   # noqa: E402
import heuristic_motoraware as HM                           # noqa: E402

FACTORS = (0.8, 1.0, 1.2, 1.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=300)
    ap.add_argument('--seed', type=int, default=777)
    ap.add_argument('--out', default=os.path.join(HERE, 'heldout'))
    args = ap.parse_args()
    assert args.seed != 20261225, 'validation seed must differ from the held-out seed'
    os.makedirs(args.out, exist_ok=True)
    cpath = os.path.expanduser('~/rl_runs/heldout/sweep_cache_s%d_n%d.json' % (args.seed, args.n))
    cache = json.load(open(cpath)) if os.path.exists(cpath) else {}
    log = lambda *a: print(time.strftime('%H:%M:%S'), *a, flush=True)
    for variant, driver in EH.VARIANTS:
        for f in FACTORS:
            for crr in (1, 0):
                for so in (0, 1):
                    key = '%s|%s|f%.2f|c%d|v%d' % (variant, driver, f, crr, so)
                    if key in cache: continue
                    t0 = time.time()
                    hm = HM.MotorAwareSlope(variant, driver, factor=f, speed_opt=bool(so), crr_sub=bool(crr))
                    r = EH.run('slope', variant, driver, 'sweep', hm, args.n, args.seed)
                    cache[key] = dict(variant=variant, driver=driver, factor=f, crr_sub=crr, speed_opt=so,
                                      success=float(r['success'].mean()), ret=float(r['ret'].mean()),
                                      metric=float(r['metric'].mean()), timeout=float(r['timeout'].mean()),
                                      grade_limit_deg=float(np.degrees(hm.limit).mean()), speed=float(hm.speed.mean()),
                                      scen_hash=r['scen_hash'])
                    json.dump(cache, open(cpath + '.tmp', 'w')); os.replace(cpath + '.tmp', cpath)
                    log('%-28s %-7s f %.1f crr %d vopt %d succ %.3f ret %6.2f  %.0fs' % (
                        variant, driver, f, crr, so, cache[key]['success'], cache[key]['ret'], time.time() - t0))
    rows = list(cache.values())
    with open(os.path.join(args.out, 'sweep_motoraware_val.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    best = {}
    for variant, driver in EH.VARIANTS:
        cand = [r for r in rows if r['variant'] == variant and r['driver'] == driver]
        b = max(cand, key=lambda r: (r['success'], r['ret']))
        spec = [r for r in cand if r['factor'] == 0.8 and r['crr_sub'] == 1 and r['speed_opt'] == 0][0]
        best['%s|%s' % (variant, driver)] = dict(factor=b['factor'], crr_sub=b['crr_sub'], speed_opt=b['speed_opt'],
                                                 val_success=b['success'], val_ret=round(b['ret'], 3),
                                                 val_success_spec_0p8=spec['success'])
    json.dump(dict(seed=args.seed, n=args.n, grid=dict(factor=FACTORS, crr_sub=[1, 0], speed_opt=[0, 1]),
                   selection='max validation success, ties by return', best=best),
              open(os.path.join(args.out, 'motoraware_tuned.json'), 'w'), indent=1)
    log('done')


if __name__ == '__main__':
    main()
