#!/usr/bin/env python3
"""Pick a checkpoint by validation SUCCESS (not return), 25 Dec 2026.

    python3 select_ckpt.py ~/swerve_metrics/fastsim/rl/seeds/slope_gm_s1 slope_gm ~/rl_runs/seeds_s1/slope_gm

Reads <out>/<task>_eval.csv (ppo_masq's eval set: seed 12345, 240 envs, motor classes cycled; it is disjoint from the
held-out seed 20261225 and the baseline-tuning seed 777, so it serves as the validation set) and picks the update
with the highest success (ties: higher return, then earlier update). Writes <out>/<task>_selected.json with that
update, its snap_u<update>.pt path, and the return-selected update (ppo_masq's best.pt) for comparison.
Why: on laptop 2 the slope eval return stayed ~18-20 from update 80 to 1600 while success fell 61 % -> 35 %
(partial climbs that time out earn nearly as much height reward as finishing), so return is a poor selector.
"""
import csv
import json
import os
import sys


def main():
    out, task, ck = sys.argv[1], sys.argv[2], os.path.expanduser(sys.argv[3])
    rows = list(csv.DictReader(open(os.path.join(out, task + '_eval.csv'))))
    for r in rows:
        r['u'] = int(r['update']); r['s'] = float(r['success']); r['ret_'] = float(r['ret'])
    bs = max(rows, key=lambda r: (r['s'], r['ret_'], -r['u']))
    br = max(rows, key=lambda r: (r['ret_'], -r['u']))
    snap = os.path.join(ck, 'snap_u%05d.pt' % bs['u'])
    d = dict(task=task, selected_by='validation success', update=bs['u'], env_steps=int(bs['env_steps']),
             val_success=bs['s'], val_return=bs['ret_'], checkpoint=snap, exists=os.path.exists(snap),
             return_selected=dict(update=br['u'], val_success=br['s'], val_return=br['ret_']), n_evals=len(rows))
    json.dump(d, open(os.path.join(out, task + '_selected.json'), 'w'), indent=1); print(json.dumps(d))


if __name__ == '__main__':
    main()
