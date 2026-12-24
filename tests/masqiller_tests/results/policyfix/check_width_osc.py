#!/usr/bin/env python3
"""check_width_osc.py trace.csv [...]: regression check 'no width-target oscillation while stationary'.
Stationary = measured speed v < 0.02 m/s. FAIL if, within any 30 s stationary stretch, the target width reverses its
direction of change 2 or more times (a limit cycle: 250 -> 500 -> 250 ...). Exit 1 on any FAIL."""
import csv, sys
bad = 0
for f in sys.argv[1:]:
    r = list(csv.DictReader(open(f)))
    worst, t_worst, prev, still = 0, None, None, []
    for x in r:
        t, v, w = float(x['t']), abs(float(x['v'])), x['target_width_mm']
        if v >= 0.02:
            still = []; prev = w; continue
        if prev is not None and w != prev:
            still.append((t, 1 if float(w) > float(prev) else -1))
        prev = w
        still = [e for e in still if t - e[0] <= 30.0]
        rev = sum(1 for a, b in zip(still, still[1:]) if a[1] != b[1])
        if rev > worst:
            worst, t_worst = rev, t
    ok = worst < 2
    bad += not ok
    print(f"{'PASS' if ok else 'FAIL'} {f}: max width-target reversals while stationary in 30 s = {worst}"
          + (f' (at t {t_worst})' if t_worst else ''))
sys.exit(1 if bad else 0)
