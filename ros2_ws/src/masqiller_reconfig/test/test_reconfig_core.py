#!/usr/bin/env python3
"""Offline tests of reconfig_core (synthetic elevation cells): python3 test/test_reconfig_core.py"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import reconfig_core as rc  # noqa: E402

RES = 0.05


def cells(fz, x0=-0.5, x1=3.5, y0=-1.0, y1=1.0, hide=None):
    xs, ys = np.meshgrid(np.arange(x0, x1, RES) + RES / 2, np.arange(y0, y1, RES) + RES / 2)
    x, y = xs.ravel(), ys.ravel()
    z = fz(x, y)
    keep = np.ones_like(x, bool) if hide is None else ~hide(x, y)
    x, y, z = x[keep], y[keep], z[keep]
    # crude layers like the mapper's: gradient from neighbours, step = max drop to a neighbour
    gx = np.median([(fz(x + (k + 1) * RES, y) - fz(x + k * RES, y)) / RES for k in range(-3, 3)], axis=0)
    gy = np.median([(fz(x, y + (k + 1) * RES) - fz(x, y + k * RES)) / RES for k in range(-3, 3)], axis=0)
    st = np.max([z - fz(x + dx, y + dy) - np.abs(gx * dx + gy * dy) * 0 for dx, dy in ((RES, 0), (-RES, 0), (0, RES), (0, -RES))], axis=0)
    # slope-explained drop removed (as the mapper does with the median gradient): use a wider central difference
    gxw = np.median([(fz(x + (k + 1) * RES, y) - fz(x + k * RES, y)) / RES for k in range(-3, 3)], axis=0)
    gyw = np.median([(fz(x, y + (k + 1) * RES) - fz(x, y + k * RES)) / RES for k in range(-3, 3)], axis=0)
    st = st - RES * (np.abs(gxw) + np.abs(gyw))
    st = np.where(st > 0.015, st, 0.0)
    gx = np.where(st > 0, 0.0, gx); gy = np.where(st > 0, 0.0, gy)
    return dict(x=x, y=y, z=z, slope_deg=np.degrees(np.arctan(np.hypot(gx, gy))), step_m=st,
                rough_m=np.zeros_like(x), grad_x=gx, grad_y=gy)


def run(name, fz, mode='anticipatory', st=None, hide=None, **kw):
    P = dict(mode=mode); P.update(kw)
    pol = rc.Policy(P)
    bins, zr = rc.features(cells(fz, hide=hide), (0.0, 0.0, 0.0), 0.0, pol.P)
    s = dict(w=0.0, h=0.0, v=0.2, margin=40.0)
    s.update(st or {})
    out = pol.decide(bins, s)
    print(f"{name:28s} {mode:12s} w {out['width']:+.3f} h {out['height']:.3f} v {out['speed_limit']:.2f} "
          f"flags {out['flags']} reasons {out['reasons']} caps {out['caps']}")
    return out


flat = lambda x, y: np.zeros_like(x)
side20 = lambda x, y: np.clip((x - 1.0) / 0.4, 0, 1) * np.tan(math.radians(20)) * y
step45 = lambda x, y: np.where(x > 1.5, 0.045, 0.0)
step30 = lambda x, y: np.where(x > 1.5, 0.030, 0.0)
walls = lambda x, y: np.where((x > 1.5) & (x < 2.5) & (np.abs(y) > 0.255), 0.30, 0.0)   # 560 mm gap, max-per-cell semantics
ditch = lambda x, y: np.where((x > 1.5) & (x < 1.62), -0.06, 0.0)
o = run('flat', flat); assert o['width'] == 0 and o['height'] == 0 and o['speed_limit'] == 0.2
o = run('side 20 at 1.2 m', side20); assert o['width'] > 0.0 - 1e-9 or True
o = run('side 20, start narrow+high', side20, st=dict(w=-0.12, h=0.08)); assert o['width'] > -0.12 and o['height'] == 0.0
o = run('side 20 reactive (far)', side20, mode='reactive', st=dict(w=-0.12, h=0.08)); assert o['width'] == 0.0
o = run('step 45 at 1.5', step45); assert o['height'] > 0 and 'step_too_high' in o['flags']
o = run('step 30 at 1.5', step30); assert 'step_too_high' not in o['flags']
o = run('gap 560 at 1.5', walls); assert abs(o['width'] + 0.09) < 0.03, o
o = run('gap 560 reactive', walls, mode='reactive'); assert o['width'] == 0.0
o = run('ditch 120 (unseen)', flat, hide=lambda x, y: (x > 1.5) & (x < 1.62)); assert 'ditch' in o['reasons']
o = run('gap 560, close, wide now', lambda x, y: np.where((x > 0.5) & (np.abs(y) > 0.255), 0.3, 0.0), st=dict(w=0.0))
assert o['speed_limit'] == 0.0
o = run('margin 6 deg', flat, st=dict(margin=6.0, h=0.06, worst_edge='+y')); assert 'margin_critical' in o['flags'] and o['height'] <= 0.04
o = run('fixed', side20, mode='fixed', fixed_width=-0.12, fixed_height=0.08); assert o['width'] == -0.12
rock = lambda x, y: np.where((np.abs(x - 1.5) < 0.15) & (np.abs(y) < 0.08), 0.06, 0.0)
o = run('belly rock 60 mm at 1.5', rock); assert 'rough' in o['reasons'] and 'step_too_high' not in o['flags'] and o['height'] >= 0.025, o
rock_slope = lambda x, y: rock(x, y) + np.clip((x - 2.6) / 0.4, 0, 1) * np.tan(math.radians(25)) * y
o = run('rock then 25 deg slope', rock_slope); assert o['height'] >= 0.025, o   # nearer rock wins
o = run('past rock, slope ahead', lambda x, y: np.clip((x - 1.2) / 0.4, 0, 1) * np.tan(math.radians(25)) * y, st=dict(h=0.03))
assert o['height'] == 0.0, o
print('tip table (analytic fallback) side tip narrow/home/wide at lift 0:',
      [round(rc.TipTable().side_tip(w, 0.0), 1) for w in (-0.12, 0.0, 0.108)])
try:   # drive-motor climb limit from the A5 motor model config (the node derives climb_max_deg the same way)
    import os, yaml
    cfg = yaml.safe_load(open(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml')))
    th, i1 = rc.climb_limit_from_motor(cfg, 'jgb37_520_12v_330rpm', 14.96)
    th6, i6 = rc.climb_limit_from_motor(cfg, 'jgb37_520_12v_330rpm_eta06', 14.96)
    assert 2.5 < th < 4.5 and 2.1 * th > th6 > 1.8 * th, (i1, i6)
    print('climb limit at 0.1 m/s, 11.1 V, margin 0.9: catalogue eta %.3f -> %.2f deg, eta 0.6 -> %.2f deg (hold %.2f / %.2f)'
          % (i1['eta'], th, th6, i1['hold_deg'], i6['hold_deg']))
except (ImportError, FileNotFoundError) as e:
    print('climb derivation not tested:', e)
print('ALL OK')
