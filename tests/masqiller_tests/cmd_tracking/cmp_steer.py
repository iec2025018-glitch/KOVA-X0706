#!/usr/bin/env python3
"""cmp_steer.py flat|slope20 : 3:1 vs 5:1 per segment (mean |err| deg over the segment, max err, settle time, body speed)."""
import json, sys, math
import numpy as np
L = ['front_left', 'front_right', 'rear_left', 'rear_right']
for g in ('3', '5'):
    d = json.load(open(f'results/st_{sys.argv[1]}_g{g}.json'))
    print(f'== {sys.argv[1]} {g}:1  seg: mean|err| deg / max / t_settle(<3 deg) s | motion start')
    tot = []
    for name, t0, t1 in d['segs']:
        rs = [r for r in d['rows'] if r['seg'] == name and r['cmd'].get('steer')]
        if not rs: continue
        t = np.array([r['t'] for r in rs])
        e = np.degrees(np.abs(np.array([[r['j'][n + '_steer_joint'][0] - r['cmd']['steer'][i] for i, n in enumerate(L)] for r in rs])))
        bad = np.where(e.max(axis=1) > 3.0)[0]
        ts = float(t[bad[-1]] - t[0]) if len(bad) else 0.0
        eff = np.abs(np.array([[r['j'][n + '_steer_joint'][2] for n in L] for r in rs]))
        tot.append(e.mean())
        print(f'{name:12s} {e.mean():5.2f} / {e.max():5.1f} / {ts:4.2f} | effort max {np.nanmax(eff):.2f}')
    print('average of segment means %.2f deg' % np.mean(tot))
    s = json.loads(d['stepper'])['steer']
    print({k: s[k] for k in ('lost_full_steps', 'slips', 'loss_events', 'stop_hits')})
