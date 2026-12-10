#!/usr/bin/env python3
"""fault_eval.json -> markdown tables (tables.md) for ANALYSIS.md."""
import json
import os
import sys

H = os.path.dirname(os.path.abspath(__file__))
R = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(H, 'fault_eval.json')))
ORDER = ['healthy/aware', 'free/aware', 'free/naive', 'locked/aware', 'locked/naive', 'stuck/aware', 'stuck/naive']
LABEL = {'healthy': 'healthy', 'free': '(a) drive dead, free', 'locked': '(b) drive dead, locked',
         'stuck': '(c) steering stuck 20 deg'}


def f(v, k=1, unit=''):
    if v is None:
        return '-'
    if isinstance(v, bool):
        return 'yes' if v else 'no'
    return f'{v * k:.{1 if k == 100 else 2 if k == 1 else 0}f}{unit}' if isinstance(v, (int, float)) else str(v)


def cm(v):
    return '-' if v is None else f'{100 * v:.1f}'


L = []
L += ['| case | controller | square RMS / max (cm) | after fault RMS / max | done | fig-8 RMS / max (cm) | after fault RMS / max | done | recovery square / fig-8 (s) | detection latency (s), verdict | odom err square / fig-8 (cm) |',
      '|---|---|---|---|---|---|---|---|---|---|---|']
for key in ORDER:
    if key not in R:
        continue
    mode, ctrl = key.split('/')
    s, e = R[key].get('square', {}), R[key].get('fig8', {})
    det = [d for d in (s.get('detection', {}), e.get('detection', {})) if d.get('latency_s') is not None]
    dl = ' / '.join(f"{d['latency_s']:.2f}" for d in det) + (f" ({det[0]['verdict']})" if det else '')
    if mode != 'healthy' and ctrl == 'naive':
        dl = 'detector off'
    elif mode != 'healthy' and not det:
        dl = 'not detected'
    L.append(f"| {LABEL[mode]} | {ctrl if mode != 'healthy' else '-'} | {cm(s.get('ect_rms_m'))} / {cm(s.get('ect_max_m'))} | "
             f"{cm(s.get('ect_rms_after_fault_m'))} / {cm(s.get('ect_max_after_fault_m'))} | {f(s.get('completed'))} | "
             f"{cm(e.get('ect_rms_m'))} / {cm(e.get('ect_max_m'))} | {cm(e.get('ect_rms_after_fault_m'))} / {cm(e.get('ect_max_after_fault_m'))} | "
             f"{f(e.get('completed'))} | {f(s.get('recovery_s'))} / {f(e.get('recovery_s'))} | {dl or '-'} | "
             f"{cm(s.get('odom_err_m'))} / {cm(e.get('odom_err_m'))} |")
L += ['', '| case | controller | top speed (m/s, cmd 0.8) | heading change in top-speed run (deg) | spin rate (rad/s, cmd 1.0) | spin centre drift (m) | max slope climbed (deg) | slope outcomes 2/4/6/8/10 | detection latency, slope runs (s) |',
      '|---|---|---|---|---|---|---|---|---|']
for key in ORDER:
    if key not in R:
        continue
    mode, ctrl = key.split('/')
    t, sp, sl = R[key].get('top', {}), R[key].get('spin', {}), R[key].get('slope', {})
    outs = '/'.join({'success': 'S', 'slow': 's', 'stall': 'x'}.get(sl.get(a, {}).get('outcome'), '-') for a in ('2', '4', '6', '8', '10'))
    lat = [sl[a]['detection'].get('latency_s') for a in ('2', '4', '6', '8', '10') if a in sl and sl[a].get('detection')]
    lat = [v for v in lat if v is not None]
    L.append(f"| {LABEL[mode]} | {ctrl if mode != 'healthy' else '-'} | {f(t.get('speed_mps'))} | {f(t.get('yaw_change_deg'))} | "
             f"{f(sp.get('yaw_rate'))} | {f(sp.get('drift_m'))} | {sl.get('max_slope_deg', '-')} | {outs} | "
             f"{(f'{min(lat):.2f}-{max(lat):.2f}' if lat else ('-' if mode == 'healthy' or ctrl == 'naive' else 'none'))} |")
L += ['', 'Slope outcomes: S success (>= 1.5 m up the 2.5 m ramp), s slow (still climbing at the end), x stall.']
open(os.path.join(H, 'tables.md'), 'w').write('\n'.join(L) + '\n')
print('\n'.join(L))
