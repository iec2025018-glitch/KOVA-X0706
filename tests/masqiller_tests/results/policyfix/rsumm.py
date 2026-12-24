import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
lo, hi = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (-9, 99)
pre = sys.argv[4] if len(sys.argv) > 4 else ''
prev = None
for x in r:
    if not lo <= float(x['x']) <= hi:
        continue
    key = (x[pre + 'w'] if pre else x['w'], x[pre + 'h'] if pre else x['h'], x[pre + 'reasons'], x[pre + 'flags'], x[pre + 'v'])
    if key != prev:
        print(x['t'], x['x'], 'w', key[0], 'h', key[1], 'v', key[4], key[2], key[3], 'gb', x.get('gbias'))
        prev = key
