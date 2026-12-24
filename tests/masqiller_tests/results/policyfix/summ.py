import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
lo, hi = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (-9, 99)
prev = None
for x in r:
    if not lo <= float(x['x']) <= hi:
        continue
    key = (x['target_width_mm'], x['target_h'], x['reasons'], x['flags'], x['limit'], x['branch'])
    if key != prev:
        print(x['t'], x['x'], x['y'], 'v', x['v'], 'w', x['width_mm'], '->', x['target_width_mm'], 'h', x['h1'], x['h2'], x['h3'], x['h4'], '->', x['target_h'], 'lim', x['limit'], x['branch'], x['reasons'], x['flags'])
        prev = key
