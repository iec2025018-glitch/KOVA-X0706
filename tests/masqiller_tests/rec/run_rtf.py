#!/usr/bin/env python3
"""run_rtf.py <run dir>: RTF of a rl_yosemite_trial / rs_run run from its own logs, no extra instrumentation.
Pairs the lap driver's wall-stamped 'x U:' lines (logs/laps.log, rcutils wall clock) with the sim time at which the
trace (drv/logs/reconf_trace.csv, col t = sim s, col 3 = lane u) first reaches that u. RTF = d(sim) / d(wall) between
the first and the last pair (and, "whole run", from the first pair to the trace's last row / file mtime). Same method for REC and no-REC runs, so the comparison is fair."""
import re, sys, os, csv
H = sys.argv[1]
laps = [l for f in ('logs/laps.log', 'laps.log') if os.path.exists(os.path.join(H, f)) for l in open(os.path.join(H, f))]
tr = next((os.path.join(H, f) for f in ('drv/logs/reconf_trace.csv', 'reconf_trace.csv') if os.path.exists(os.path.join(H, f))), None)
rows = [(float(r[0]), float(r[2])) for r in list(csv.reader(open(tr)))[1:] if len(r) > 2] if tr else []
pairs = []
for l in laps:
    m = re.match(r'\[INFO\] \[(\d+\.\d+)\] \[demo_reconf\]: x (-?\d+\.\d+):', l)
    if not m: continue
    wt, u = float(m.group(1)), float(m.group(2))
    st = next((t for t, uu in rows if uu >= u - 1e-3), None)
    if st is not None: pairs.append((wt, st, u))
if len(pairs) < 2 or pairs[-1][0] - pairs[0][0] < 1:
    print('rtf ? (not enough lap lines)'); sys.exit(1)
(w0, s0, u0), (w1, s1, u1) = pairs[0], pairs[-1]
# whole-run span: first lap line -> last trace row (its file mtime = wall time of the last row); works for runs
# where the robot stops early (steps), whose lap lines all fall in the first few sim seconds
span = ''
if rows:
    wl = os.path.getmtime(tr)
    if wl - w0 > 5:
        span = f'   whole run: rtf {(rows[-1][0] - s0) / (wl - w0):.3f} (sim {rows[-1][0] - s0:.1f} s / wall {wl - w0:.1f} s)'
print(f'rtf {(s1 - s0) / (w1 - w0):.3f}  (sim {s1 - s0:.1f} s / wall {w1 - w0:.1f} s, u {u0:.2f} -> {u1:.2f}, {len(pairs)} lap lines){span}')
