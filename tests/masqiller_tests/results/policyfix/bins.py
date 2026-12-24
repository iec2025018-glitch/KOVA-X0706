import csv, sys, collections
"""bins.py trace.csv lo hi step : per x-bin: mean v, target widths, target lifts, main reasons/flags"""
lo, hi, st = map(float, sys.argv[2:5])
B = collections.defaultdict(list)
for x in csv.DictReader(open(sys.argv[1])):
    X = float(x['x'])
    if lo <= X < hi: B[int((X - lo) // st)].append(x)
for k in sorted(B):
    r = B[k]; v = [float(x['v']) for x in r]
    tw = sorted({x['target_width_mm'] for x in r}); th = sorted({x['target_h'] for x in r}, key=lambda s: float(s or 0))
    rs = collections.Counter(z for x in r for z in (x['flags'] or '').split('|') if z)
    br = collections.Counter(x['branch'] for x in r)
    print(f"x {lo+k*st:5.1f} dt {float(r[-1]['t'])-float(r[0]['t']):5.1f}s v {sum(v)/len(v):.2f} w {'/'.join(tw)} h {'/'.join(th)} br {dict(br.most_common(2))} flags {dict(rs.most_common(3))}")
