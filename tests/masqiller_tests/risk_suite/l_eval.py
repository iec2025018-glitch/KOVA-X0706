#!/usr/bin/env python3
"""l_eval.py <run dir>: lift-compensation live check (main's pass rule). PASS = no path_blocked rows on the reverse legs over the
reconf rocks (x 7.5-9.2), lift_m present in the /elevation_map/stats samples, and no path_blocked payload with ground_z < -0.06
(the ground-drop-after-lift signature: v4 -0.043 ... v5/g2 -0.112). Reverse leg = odd completed-leg count while travelling."""
import csv, sys, os, re
d = sys.argv[1]; rows = list(csv.DictReader(open(os.path.join(d, 'mon.csv'))))
def f(v):
    try: return float(v)
    except: return float('nan')
rev = [r for r in rows if r['leg'] not in ('', None) and int(f(r['leg'])) % 2 == 1 and 7.5 <= f(r['x']) <= 9.2]
pb = [r for r in rev if r['branch'] == 'path_blocked']
st = open(os.path.join(d, 'stats_samples.txt')).read() if os.path.exists(os.path.join(d, 'stats_samples.txt')) else ''
lift = re.findall(r'lift_m[^0-9-]*(-?[0-9.]+)', st)
gz = [float(g) for g in re.findall(r"'ground_z': (-?[0-9.]+)", open(os.path.join(d, 'stack.log'), errors='replace').read())]
drop = [g for g in gz if g < -0.06]
legs = max([int(f(r['leg'])) for r in rows if r['leg'] != ''] or [0])
print(f"reverse rows over rocks: {len(rev)}, path_blocked among them: {len(pb)} ({len(pb)*0.5:.1f} sim s)")
print(f"lift_m in stats: {len(lift)} samples, values {sorted(set(lift))[:12]}")
print(f"path_blocked payloads: {len(gz)}, ground_z values {sorted(set(gz))[:10]}, drops < -0.06: {len(drop)}")
ok = len(rev) > 0 and not pb and len(lift) > 0 and not drop
print(f"legs {legs}; LIFTCOMP {'PASS' if ok else 'FAIL'}" + ('' if rev else ' (no reverse rows over the rocks: not exercised)'))
sys.exit(0 if ok else 1)
