#!/usr/bin/env python3
"""ana_rev.py RUN_DIR [x_lo x_hi]: out-and-back summary per leg (time, recoveries, yaw spread, lift in a window)."""
import csv, sys, os, collections
d = sys.argv[1]; lo, hi = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (8.5, 10.5)
f = d if d.endswith('.csv') else os.path.join(d, 'trace.csv'); r = list(csv.DictReader(open(f)))
legs = collections.OrderedDict()
for x in r: legs.setdefault(x['leg'], []).append(x)
for k, rows in legs.items():
    t = [float(x['t']) for x in rows]; xs = [float(x['x']) for x in rows]; yaw = [float(x['yaw']) for x in rows]
    br = collections.Counter(x['branch'] for x in rows)
    ch = lambda s: sum(1 for a, b in zip(s, s[1:]) if a != b)
    entries = lambda name: sum(1 for a, b in zip(rows, rows[1:]) if b['branch'] == name and a['branch'] != name)
    win = [x for x in rows if lo <= float(x['x']) <= hi]
    th = [float(x['target_h']) for x in win if x['target_h'] not in ('', 'None')]
    blind = sum(1 for x in win if 'blind' in x['flags'] or 'blind' in x['reasons'])
    print(f"leg {k}: t {t[0]:.0f}-{t[-1]:.0f} ({t[-1]-t[0]:.0f} s) x {xs[0]:.2f}->{xs[-1]:.2f} | yaw {min(yaw):.1f}..{max(yaw):.1f} | "
          f"recovery entries {entries('recovery')} failed {entries('failed')} | width tgt changes {ch([x['target_width_mm'] for x in rows])} | "
          f"window x {lo}-{hi}: n {len(win)} blind {blind} lift tgt min {min(th) if th else None} max {max(th) if th else None} "
          f"time {sum(1 for _ in win)*0.1:.0f} s | branches {dict(br.most_common(6))}")
