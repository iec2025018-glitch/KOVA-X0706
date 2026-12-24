#!/usr/bin/env python3
"""p_eval.py <run>: passage-exit fix check (main's rule). Reverse legs (odd completed-leg count): gap_memory appears in reasons
while reversing out of passage 2 (x 19.5-22.5); the width returns to home (|width| < 5 mm) only once x < 20.6 (first home row after
the passage is narrow); no stall (summary.json); reverse rocks x 7.5-9.2: 0 path_blocked rows."""
import csv, json, sys, os
d = sys.argv[1]; R = list(csv.DictReader(open(os.path.join(d, 'mon.csv')))); S = json.load(open(os.path.join(d, 'summary.json')))
f = lambda v: float(v) if v not in ('', None) else float('nan')
ok = True
for leg in sorted({int(f(r['leg'])) for r in R if r['leg'] != '' and int(f(r['leg'])) % 2 == 1}):
    rows = [r for r in R if r['leg'] != '' and int(f(r['leg'])) == leg]
    p2 = [r for r in rows if 19.5 <= f(r['x']) <= 22.5]
    gm = sum('gap_memory' in r['reasons'] for r in p2)
    narrow = [i for i, r in enumerate(rows) if 21.0 <= f(r['x']) <= 22.2 and f(r['width']) < -0.05]
    home_x = None
    if narrow:
        for r in rows[narrow[-1]:]:
            if abs(f(r['width'])) < 0.005: home_x = f(r['x']); break
    rocks_pb = sum(r['branch'] == 'path_blocked' for r in rows if 7.5 <= f(r['x']) <= 9.2)
    rocks_n = sum(7.5 <= f(r['x']) <= 9.2 for r in rows)
    l_ok = gm > 0 and (home_x is None or home_x < 20.6) and rocks_pb == 0
    ok &= l_ok
    print(f"reverse leg {leg + 1}: passage-2 rows {len(p2)}, gap_memory rows {gm}, narrow in passage {len(narrow)}, width home at x {home_x}, "
          f"rocks rows {rocks_n} path_blocked {rocks_pb} -> {'ok' if l_ok else 'FAIL'}")
st = S.get('stalls') or []
print(f"stalls: {st}"); ok &= not st
print(f"legs {S.get('legs')}; PASSAGE {'PASS' if ok else 'FAIL'}")
