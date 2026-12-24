#!/usr/bin/env python3
"""No-grass regression check (grass fix): on a world WITHOUT vegetation the vegetation layer must stay off.
  noveg_check.py <run dir> [max_veg_cells]
PASS when, over the whole run, no /reconfig/status reason or flag mentions vegetation (trace.csv columns 'reasons',
'flags', 'veg') and every 1 Hz cells snapshot has at most max_veg_cells (default 0) cells with veg >= 1.
Prints a JSON summary; exit code 0 = PASS, 1 = FAIL."""
import csv
import glob
import json
import sys

import numpy as np

run = sys.argv[1]
lim = int(sys.argv[2]) if len(sys.argv) > 2 else 0
rows = list(csv.reader(open(run + '/trace.csv')))
bad_reason = [r for r in rows[1:] if 'vegetation' in r[10] or 'veg_' in r[9]]
snaps = sorted(glob.glob(run + '/cells_*.npz'))
counts = []
worst = None
for f in snaps:
    D = np.load(f)
    if 'veg' not in D:
        continue
    v = np.nan_to_num(D['veg'])
    n = int((v >= 1).sum())
    counts.append(n)
    if worst is None or n > worst[0]:
        sel = v >= 1
        worst = (n, f.split('/')[-1], [[round(float(a), 2), round(float(b), 2)] for a, b in zip(D['x'][sel][:12], D['y'][sel][:12])],
                 [round(float(a), 3) for a in D['robot']])
x = [float(r[1]) for r in rows[1:]]
out = dict(rows=len(rows) - 1, x_max=round(max(x), 2) if x else None, snapshots=len(counts),
           veg_cells_max=max(counts) if counts else None, veg_cells_mean=round(float(np.mean(counts)), 2) if counts else None,
           snapshots_with_veg=int(sum(c > lim for c in counts)), status_rows_with_vegetation=len(bad_reason),
           first_bad_row=bad_reason[0][:2] + bad_reason[0][9:11] if bad_reason else None,
           worst=dict(n=worst[0], file=worst[1], cells=worst[2], robot=worst[3]) if worst and worst[0] > lim else None)
out['pass'] = bool(counts) and out['snapshots_with_veg'] == 0 and not bad_reason
print(json.dumps(out))
sys.exit(0 if out['pass'] else 1)
