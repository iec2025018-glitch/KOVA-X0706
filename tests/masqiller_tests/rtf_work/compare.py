#!/usr/bin/env python3
"""compare.py <run_dir>...: per-leg zone summary of reconf_trace.csv (demo lane: passage 2.5-3.7, rocks 7.5-9,
side slope 12.5-17.5, passage 21-22.2 m). One line per run and leg; values: sim s for the leg (x 0.5 -> 24 or back),
mean speed, min width in the passages, max mean lift on the rocks, max width / max |roll| / min margin on the slope."""
import csv, sys, os
ZONES = {'pass1': (2.5, 3.7), 'rocks': (7.5, 9.0), 'slope': (12.5, 17.5), 'pass2': (21.0, 22.2)}
def f(v):
    try: return float(v)
    except: return None
for d in sys.argv[1:]:
    p = os.path.join(d, 'reconf_trace.csv') if os.path.isdir(d) else d
    rows = list(csv.DictReader(open(p)))
    for leg in (0, 1):
        R = [r for r in rows if r['leg'] == str(leg)]
        if not R: continue
        x = [f(r['x']) for r in R]; t = [f(r['t']) for r in R]
        lo, hi = (0.5, 24.0) if leg == 0 else (24.0, 0.5)
        t0 = next((ti for ti, xi in zip(t, x) if (xi > lo if leg == 0 else xi < lo)), None)
        t1 = next((ti for ti, xi in zip(t, x) if (xi >= hi if leg == 0 else xi <= hi)), None)
        def zone(z):
            a, b = ZONES[z]; return [r for r in R if a <= f(r['x']) <= b]
        def mx(rs, k, fn=max):
            v = [f(r[k]) for r in rs if f(r[k]) is not None]; return round(fn(v), 1) if v else None
        lift = lambda rs: round(max((sum(f(r[h]) for h in ('h1', 'h2', 'h3', 'h4')) / 4 for r in rs), default=float('nan')), 1)
        s = zone('slope')
        out = dict(leg=leg, leg_s=round(t1 - t0, 1) if t0 is not None and t1 is not None else None,
                   v_mean=round(abs(hi - lo) / (t1 - t0), 3) if t0 is not None and t1 is not None else None,
                   w_pass1=mx(zone('pass1'), 'width_mm', min), w_pass2=mx(zone('pass2'), 'width_mm', min),
                   lift_rocks=lift(zone('rocks')) if zone('rocks') else None, w_slope=mx(s, 'width_mm'),
                   roll_slope=max((abs(f(r['roll'])) for r in s), default=None), margin_min=mx(R, 'margin', min),
                   done=t1 is not None)
        if leg == 0 and t0 is not None:
            out['t_at_2_5_10_15_20'] = [next((round(ti - t0, 1) for ti, xi in zip(t, x) if xi >= m), None) for m in (2, 5, 10, 15, 20)]
            out['x_end'] = round(x[-1], 2)
            br = [r['branch'] for r in R]; seq = [b for i, b in enumerate(br) if i == 0 or b != br[i - 1]]
            out['branches'] = '>'.join(seq[:12])
        print(f"{os.path.basename(d.rstrip('/')):16s} " + '  '.join(f'{k} {v}' for k, v in out.items()))
