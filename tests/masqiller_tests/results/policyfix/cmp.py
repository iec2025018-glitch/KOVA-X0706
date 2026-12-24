import csv, sys
"""cmp.py trace.csv lo hi : window metrics along x"""
r = [x for x in csv.DictReader(open(sys.argv[1])) if float(sys.argv[2]) <= float(x['x']) <= float(sys.argv[3])]
if not r: print('no rows'); sys.exit()
f = lambda k: [float(x[k]) for x in r if x[k] not in ('', 'None')]
t = f('t'); v = f('v'); tw = [x['target_width_mm'] for x in r]; th = [x['target_h'] for x in r]
ch = lambda s: sum(1 for a, b in zip(s, s[1:]) if a != b)
cnt = lambda k: sum(1 for x in r if k in x['flags'] or k in x['branch'])
lift = sum(1 for h in th if h not in ('', 'None') and float(h) > 1) / len(r)
print(f"dt {t[-1]-t[0]:.1f}s  v mean {sum(v)/len(v):.2f} min {min(v):.2f} max {max(v):.2f} | width tgt {sorted(set(tw))[:6]} changes {ch(tw)} | "
      f"h tgt changes {ch(th)} lift>0 {100*lift:.0f}% max {max(float(h) for h in th if h not in ('', 'None')):.0f} | ticks: climb_limited {cnt('climb_limited')} step_too_high {cnt('step_too_high')} "
      f"impassable {sum(1 for x in r if 'impass' in x['branch'] or 'attempt' in x['branch'])} conflict {cnt('conflict')} gap_too_narrow {cnt('gap_too_narrow')} n {len(r)}")
