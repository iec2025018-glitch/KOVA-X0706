"""trace_sum.py <run dir>: Y2b verdict summary from reconf_trace.csv + summary.json."""
import csv, json, sys, collections
R = sys.argv[1]
rows = list(csv.DictReader(open(R + '/drv/logs/reconf_trace.csv')))
S = json.load(open(R + '/summary.json')) if __import__('os').path.exists(R + '/summary.json') else {}
print({k: S.get(k) for k in ('verdict', 'notes', 'sim_s', 'rtf', 'laps', 'dist_m', 'x_max', 'first_move_sim_s', 'stalls')})
rc, fc = collections.Counter(), collections.Counter()
for r in rows:
    for k in filter(None, r['reasons'].split('|')): rc[k] += 1
    for k in filter(None, r['flags'].split('|')): fc[k] += 1
print('rows', len(rows), 'reasons', dict(rc), 'flags', dict(fc))
first = {}
for r in rows:
    for k in filter(None, (r['reasons'] + '|' + r['flags']).split('|')):
        first.setdefault(k, (r['t'], r['x'], r['y']))
print('first seen (t,x,y):', first)
ws = [int(r['target_width_mm']) for r in rows if r['target_width_mm']]
print('target widths', collections.Counter(ws).most_common(5), 'limit min', min(float(r['limit']) for r in rows if r['limit']))
xs = [(float(r['t']), float(r['x']), float(r['y'])) for r in rows]
print('progress every ~20 s:', [(round(t), round(x, 2), round(y, 2)) for t, x, y in xs[::max(1, len(xs) // 12)]])
