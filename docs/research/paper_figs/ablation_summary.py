#!/usr/bin/env python3
"""ablation_summary.py (25 Dec 19:05): reconfiguration ablation on the reconf course (risk_suite/queue_ablation.sh),
anticipatory vs reactive vs fixed, from each run's mon.csv (2 Hz monitor rows):
  dist_m     path length over the run (sum of |dxy| between rows, nan rows skipped)
  energy_Wh  sum v_batt * i_sum * dt (i_sum = total motor current, A)
  Wh_per_m   energy / distance
  lap_s      sim s from the first move to the last row (T_SIM 200 cap)
  min_margin the smallest tip margin seen (deg; the 'margin' column)
  stops      rows in a stop branch (path_blocked / impassable)
  verdict    rs_analyze.py's last line
n = 1 per mode tonight: a pilot, not a result. Usage: ablation_summary.py [tag ...] (default ABL_*)."""
import csv, glob, math, os, sys, json
RS = os.path.expanduser('~/swerve_metrics/masqiller_tests/risk_suite/runs')
tags = sys.argv[1:] or sorted(os.path.basename(d) for d in glob.glob(os.path.join(RS, 'ABL_*')) if os.path.isdir(d))
f = lambda v: float(v) if v not in ('', 'nan', None) else math.nan
out = []
for t in tags:
    p = os.path.join(RS, t, 'mon.csv')
    if not os.path.exists(p): continue
    rows = list(csv.DictReader(open(p)))
    d = e = 0.0; prev = None; stops = 0; mm = math.inf; t0 = None; tl = None
    for r in rows:
        ts, x, y = f(r['t_sim']), f(r['x']), f(r['y'])
        if math.isnan(x) or math.isnan(ts): continue
        if prev:
            dt = ts - prev[0]
            if 0 < dt < 5:
                d += math.hypot(x - prev[1], y - prev[2])
                vb, i = f(r['v_batt']), f(r['i_sum'])
                if not (math.isnan(vb) or math.isnan(i)): e += vb * i * dt / 3600
        if t0 is None and abs(f(r['v']) or 0) > 0.02: t0 = ts
        tl = ts; prev = (ts, x, y)
        stops += r['branch'] in ('path_blocked', 'impassable')
        m = f(r['margin']); mm = min(mm, m) if not math.isnan(m) else mm
    ver = ''
    a = os.path.join(RS, t + '.analyze.txt')
    if os.path.exists(a): ver = open(a).read().strip().splitlines()[-1]
    prog = next((w.split('=')[1] for w in ver.split() if w.startswith('progress=')), '?')
    out.append(dict(tag=t, dist_m=round(d, 1), energy_Wh=round(e, 3), Wh_per_m=round(e / d, 4) if d > 1 else None,
                    lap_s=round(tl - t0, 1) if t0 is not None else None, min_margin=round(mm, 1) if mm < math.inf else None,
                    stop_rows=stops, progress=prog))
print(f"{'run':18s} {'dist m':>7s} {'Wh':>7s} {'Wh/m':>7s} {'time s':>7s} {'min margin':>10s} {'stop rows':>9s} progress")
for o in out:
    print(f"{o['tag']:18s} {o['dist_m']:7.1f} {o['energy_Wh']:7.3f} {o['Wh_per_m'] if o['Wh_per_m'] is not None else 'n/a':>7} "
          f"{o['lap_s'] if o['lap_s'] is not None else 'n/a':>7} {o['min_margin'] if o['min_margin'] is not None else 'n/a':>10} {o['stop_rows']:9d} {o['progress']}")
json.dump(out, open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'ablation_summary.json'), 'w'), indent=1)
