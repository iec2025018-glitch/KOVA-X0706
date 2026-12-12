#!/usr/bin/env python3
"""Driver stall statistics from gate traces (DRIVER_FLIP_12DEC.md): python3 drv_trace_stats.py <tag> [<tag> ...]

Reads logs/trace_<tag>.jsonl (trace_rec.py) and logs/spawn_<tag>.log. Per /motor_model/state sample (2 Hz; motor-model
runs only) with a moving /cmd_vel_nav (latest cmd record within 1 s; |v| > 0.01 m/s or |wz| > 0.02 rad/s):
  req0      fraction with every swerve_driver wheel request 0 ('req', p6 traces on; else the motor output 'cmd')
  req0_side the same for samples with some module direction within 20 deg of sideways
  out0      fraction with every motor output 0
plus steering travel of the measured angles (rad per minute, from 'steer'), max winding temperature, and the number
of swerve_driver "common steer gate ... per-module gating" warnings in the spawn log. Runs without the motor model
use the 'wheel' records (/wheel_controller/commands) instead.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
HX, HY = 0.1403, 0.238
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def stats(tag):
    f = os.path.join(HERE, 'logs', f'trace_{tag}.jsonl')
    if not os.path.exists(f):
        return None
    cmds, mot, whl = [], [], []
    for line in open(f):
        d = json.loads(line)
        if d['k'] == 'cmd':
            cmds.append(d)
        elif d['k'] == 'motor':
            mot.append(d)
        elif d['k'] == 'wheel':                    # /wheel_controller/commands (trace_rec 12 Dec drvA on)
            whl.append(dict(d, cmd=d['req']))
    if not mot:                                    # no motor model (ideal): the driver output is the wheel command
        mot = whl
    n = n0 = ns = ns0 = no0 = 0; k = 0; tmax = 0.0; travel = 0.0; prev = None
    for m in mot:
        tmax = max(tmax, max(m.get('temp_c', [0])))
        st = m.get('steer')
        if st and prev:
            travel += sum(abs(a - b) for a, b in zip(st, prev))
        prev = st or prev
        while k + 1 < len(cmds) and cmds[k + 1]['t'] <= m['t']:
            k += 1
        if not cmds or cmds[k]['t'] > m['t'] or m['t'] - cmds[k]['t'] > 1.0:
            continue
        c = cmds[k]
        if math.hypot(c['vx'], c['vy']) <= 0.01 and abs(c['wz']) <= 0.02:
            continue
        req = m.get('req') or m['cmd']
        z = all(abs(x) < 1e-6 for x in req); zo = all(abs(x) < 1e-6 for x in m['cmd'])
        near = False
        for sx, sy in SIGNS:
            mx, my = c['vx'] - c['wz'] * sy * HY, c['vy'] + c['wz'] * sx * HX
            if math.hypot(mx, my) > 0.01 and abs(abs(math.atan2(my, mx)) - math.pi / 2) < math.radians(20):
                near = True
        n += 1; n0 += z; no0 += zo; ns += near; ns0 += near and z
    dur = (mot[-1]['t'] - mot[0]['t']) / 60.0 if len(mot) > 1 else float('nan')
    sp = os.path.join(HERE, 'logs', f'spawn_{tag}.log')
    warn = sum('per-module gating' in l for l in open(sp, errors='replace')) if os.path.exists(sp) else -1
    on = any('steer_hysteresis on' in l for l in open(sp, errors='replace')) if os.path.exists(sp) else None
    return dict(tag=tag, n=n, req0=n0 / max(n, 1), n_side=ns, req0_side=ns0 / max(ns, 1), out0=no0 / max(n, 1),
                req_field='req' if mot and 'req' in mot[0] else 'cmd', steer_travel_per_min=travel / dur if dur else 0,
                temp_max=tmax, gate_fallback_warnings=warn, hysteresis_on=on, minutes=dur)


if __name__ == '__main__':
    for t in sys.argv[1:]:
        s = stats(t)
        if s is None:
            print(t, 'no trace'); continue
        print(f"{t}: hyst {s['hysteresis_on']} n {s['n']} {s['req_field']}0 {s['req0']:.2f} near-sideways {s['req0_side']:.2f} "
              f"(n {s['n_side']}) out0 {s['out0']:.2f} steer travel {s['steer_travel_per_min']:.1f} rad/min "
              f"Tmax {s['temp_max']:.0f} C fallback warnings {s['gate_fallback_warnings']} ({s['minutes']:.1f} sim min)")
