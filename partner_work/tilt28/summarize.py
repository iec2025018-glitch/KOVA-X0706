#!/usr/bin/env python3
"""summarize.py <episodes dir>: tables for the tilt and kerb jobs, with 95 % Wilson intervals (standard library only)."""
import csv, glob, math, os, sys


def wil(k, n, z=1.96):
    if n == 0: return '-'
    p = k / n; c = (p + z * z / (2 * n)) / (1 + z * z / n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return '%.0f%% [%.0f, %.0f]' % (100 * p, 100 * max(0, c - h), 100 * min(1, c + h))


R = [r for f in sorted(glob.glob(os.path.join(sys.argv[1], '*.csv'))) for r in csv.DictReader(open(f))]
S = lambda k, c, x, t=None: [r for r in R if r['kind'] == k and r['controller'] == c and r['setting'] == str(x) and t in (None, r['task'])]
ok = lambda q: sum(r['outcome'] == 'success' for r in q)
C = ('scripted', 'mt', 'mt_fixtip')
print('## Success with the robot tilt limit off / on\n\n| Task | Controller | off (35 deg) | on (28 deg) | episodes past 28 deg, off | stopped at 28 deg, on | already past 28 deg at the start |\n|---|---|---|---|---|---|---|')
for t in ('stuck', 'ditch', 'slope', 'side', 'steps'):
    for c in C:
        a, b = S('tilt', c, 0, t), S('tilt', c, 28, t)
        if a and b: print('| %s | %s | %s | %s | %d%% | %d%% | %d%% |' % (t, c, wil(ok(a), len(a)), wil(ok(b), len(b)), 100 * sum(float(r['max_tilt_deg']) > 28 for r in a) / len(a),
                          100 * sum(r['outcome'] == 'over_tilt' for r in b) / len(b), 100 * sum(float(r['start_tilt_deg']) > 28 for r in b) / len(b)))
print('\n## Kerb of a fixed height\n\n| Height | Controller | all motors | GM37-555 class | 330 rpm | 107 rpm | tipped | median best x, 555 (m) |\n|---|---|---|---|---|---|---|---|')
for h in (40, 50, 60, 70, 80):
    for c in C:
        a = S('kerb', c, h)
        if not a: continue
        m = {k: [r for r in a if r['motor'] == k] for k in ('m555', 'm330', 'm107enc')}; x = sorted(float(r['max_x_m']) for r in m['m555'])
        print('| %d mm | %s | %s | %s | %d/%d | %d/%d | %d%% | %.2f |' % (h, c, wil(ok(a), len(a)), wil(ok(m['m555']), len(m['m555'])), ok(m['m330']), len(m['m330']), ok(m['m107enc']), len(m['m107enc']),
              100 * sum(r['outcome'] == 'tipped' for r in a) / len(a), x[len(x) // 2]))
