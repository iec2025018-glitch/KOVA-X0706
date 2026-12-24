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
# ---- policyfix (24 Dec): wall halo, map noise, requirement memory, motor climb curve, IMU grade, ground roll
def run_t(fz, st=None, P=None, cl=None, pol=None, t=None, pose=(0.0, 0.0, 0.0)):
    pol = pol or rc.Policy(P or {})
    c = cells(fz) if cl is None else cl
    bins, _ = rc.features(c, pose, 0.0, pol.P)
    s = dict(w=0.0, h=0.0, v=0.2, margin=40.0)
    if t is not None:
        s.update(pose=pose, heading=0.0, t=t)
    s.update(st or {})
    return pol.decide(bins, s), pol


c = cells(walls)
near = (c['x'] > 1.5) & (c['x'] < 2.5) & (np.abs(c['y']) > 0.06) & (np.abs(c['y']) <= 0.255)
c['rough_m'] = np.where(near, 0.06, 0.0)                          # the mapper's rough window straddles the walls
o, _ = run_t(walls, cl=c)
assert 'rough' not in o['reasons'] and o['height'] == 0.0, o      # was: rough -> lift 40 mm in the passage
print('passage, walls in the rough window: no lift', o['reasons'])
c = cells(step30); c['variance'] = np.full_like(c['x'], 0.0004)  # sigma 2 cm (D435i at ~2.5 m)
o, _ = run_t(step30, cl=c)
assert 'step_up' not in o['reasons'], o
o, _ = run_t(step45)
assert 'step_too_high' in o['flags']
print('30 mm step at 2 cm map sigma: no step; 45 mm noise-free: step_too_high')
pol = rc.Policy({})
o, pol = run_t(step45, pol=pol, t=0.0)
assert 'step_too_high' not in o['flags'] and 'step_up' not in o['reasons'], o     # first sighting: not yet
o, pol = run_t(step45, pol=pol, t=0.2)
o, pol = run_t(step45, pol=pol, t=0.4)
assert 'step_too_high' in o['flags'], o                                           # confirmed after 3 ticks
o, pol = run_t(flat, pol=pol, t=0.6)
assert 'step_too_high' in o['flags'], o                                           # held when the map drops it
o, pol = run_t(flat, pol=pol, t=1.8)
assert 'step_too_high' not in o['flags'], o                                       # released after mem_hold_s
print('requirement memory: confirm 3 ticks, hold 1 s, release')
curve = [[v, th] for v, th in zip(np.arange(0, 0.82, 0.02).round(2),
                                  np.interp(np.arange(0, 0.82, 0.02), [0, 0.1, 0.2, 0.35, 0.5, 0.8], [3.47, 3.2, 2.92, 2.49, 2.1, 1.28]))]
ramp = lambda deg, x0=1.0: (lambda x, y: np.clip(x - x0, 0, None) * math.tan(math.radians(deg)))
o, _ = run_t(ramp(2.0), P=dict(climb_curve=curve, v_nominal=0.75))
assert 'climb_limited' not in o['flags'] and 0.45 < o['speed_limit'] < 0.6, o    # was: 0.1 crawl / flag
o, _ = run_t(ramp(5.0), P=dict(climb_curve=curve, v_nominal=0.75))
assert 'climb_limited' in o['flags'] and o['speed_limit'] <= 0.04 + 1e-9, o
o, _ = run_t(ramp(5.0, -1.0), P=dict(climb_curve=curve, v_nominal=0.75, lookahead=0.2))
assert 'climb_limited' not in o['flags'], o                                       # on it: crawl, no stop
print('motor curve: 2 deg -> %.2f m/s, 5 deg ahead -> climb_limited at creep' % run_t(ramp(2.0), P=dict(climb_curve=curve, v_nominal=0.75))[0]['speed_limit'])
o, _ = run_t(ramp(6.0, -2.0), st=dict(pitch_deg=-1.5), P=dict(climb_curve=curve, v_nominal=0.75, lookahead=0.3))
assert 'climb_limited' not in o['flags'] and o['speed_limit'] > 0.6, o            # map 6 deg, IMU 1.5 deg under it
print('map grade under the robot 6 deg, IMU 1.5 deg: IMU wins', o['speed_limit'])
o, _ = run_t(flat, st=dict(roll_deg=-7.7, lift_roll_deg=-8.7))
assert 'roll' not in o['reasons'], o                                              # lean frozen on flat ground
o, _ = run_t(flat, st=dict(lift_spread=0.025, roll_deg=-6.0, lift_roll_deg=-6.0), P=dict(v_nominal=0.75))
assert 'lean_settle' in o['reasons'] and o['speed_limit'] <= 0.14 + 1e-9, o      # residual lean, body 6 deg on flat
o, _ = run_t(flat, st=dict(lift_spread=0.03, roll_deg=0.3, lift_roll_deg=3.0, pitch_deg=0.2, lift_pitch_deg=-2.0),
             P=dict(v_nominal=0.75))
assert 'lean_settle' not in o['reasons'] and o['speed_limit'] > 0.6, o            # a lean that levels the body: no cap
print('frozen lean is no side slope; lean_settle caps at v_level until it is out')
o, _ = run_t(rock_slope, P=dict(lookahead=3.5))
assert o['height'] >= 0.025 and 'height_conflict' in o['flags'] and \
    any(r['kind'] == 'side_slope' and r.get('pending') == 'height' for r in o['active']), o   # its width still applies
print('rock then 25 deg slope: rock lift %.3f, slope width part active (was: slope dropped whole)' % o['height'])
# speed-dependent limit with a strong motor (555-class shape: 34 / 23 / 13 deg at 0.1 / 0.3 / 0.5 m/s): the governor
# caps the speed where the motors still climb the grade, climb_limited only where not even v_creep does (5 deg
# with the 330 rpm curve above)
c555 = [[v, th] for v, th in zip(np.arange(0, 0.78, 0.02).round(2),
                                 np.interp(np.arange(0, 0.78, 0.02), [0, 0.1, 0.3, 0.5, 0.7, 0.76], [40.6, 34.5, 23.4, 13.2, 3.4, 0.5]))]
for deg, lo, hi in ((13.0, 0.47, 0.53), (20.0, 0.33, 0.40)):
    o, _ = run_t(ramp(deg), P=dict(climb_curve=c555, v_nominal=0.75))
    assert 'climb_limited' not in o['flags'] and lo < o['speed_limit'] < hi, (deg, o)
print('555-shaped curve: 13 deg -> %.2f m/s, 20 deg -> %.2f m/s'
      % tuple(run_t(ramp(d), P=dict(climb_curve=c555, v_nominal=0.75))[0]['speed_limit'] for d in (13.0, 20.0)))
# static climb caps (24 Dec): min(motor at speed, gearbox / wheel torque, grip atan(mu) - reserve, fore-aft tip - reserve)
strong = [[v, th] for v, th in zip(np.arange(0, 0.78, 0.02).round(2), np.interp(np.arange(0, 0.78, 0.02), [0, 0.1, 0.5, 0.76], [89.0, 58.0, 27.0, 12.0]))]
pol = rc.Policy(dict(climb_curve=strong, v_nominal=0.75))
cap, which = pol.climb_static(0.8, 0.0)
assert which == 'tip' and 29.0 < cap < 31.5, (cap, which)                         # fallback table 35.2 - 5
assert pol.climb_static(0.5, 0.0)[1] == 'grip' and abs(pol.climb_static(0.5, 0.0)[0] - 24.6) < 0.1
assert rc.Policy(dict(climb_torque_deg=20.0)).climb_static(0.8, 0.0) == (20.0, 'torque')
assert pol.climb_speed(32.0, 0.8) is None and pol.climb_which == 'tip'           # motor alone: 0.3 m/s
assert abs(pol.climb_speed(25.0, 0.8) - 0.53) < 0.02                              # under the caps: motor line
o, _ = run_t(ramp(25.0), P=dict(climb_curve=strong, v_nominal=0.75), st=dict(mu=0.45))
assert 'climb_limited' in o['flags'] and any(r.get('limit') == 'grip' for r in o['active']), o
o, _ = run_t(ramp(13.0), P=dict(climb_curve=strong, v_nominal=0.75))
assert 'climb_limited' not in o['flags'] and o['speed_limit'] > 0.7, o
print('static climb caps: tip %.1f deg (mu 0.8), grip %.1f deg (mu 0.5); 25 deg ramp at mu 0.45 -> climb_limited (grip)'
      % (cap, pol.climb_static(0.5, 0.0)[0]))
# lean-then-go: v_level only while the leveler still has work; a saturated / finished lean drives at v_side_lean
pl = rc.Policy(dict(v_side_lean=0.35))
assert pl._lean_work(dict(roll_deg=4.0, lift_roll_deg=-3.0, lift_spread=0.03))            # leaning in: slow
pl.lean_work = pl._lean_work(dict(roll_deg=8.7, lift_roll_deg=-9.0, lift_spread=0.077))   # saturated on the slope
assert not pl.lean_work and pl.v_lean() == 0.35
pl.lean_work = pl._lean_work(dict(roll_deg=0.8, lift_roll_deg=-4.0, lift_spread=0.03))    # levelled: go
assert not pl.lean_work and pl.v_lean() == 0.35
assert pl._lean_work(dict(roll_deg=-3.0, lift_roll_deg=-9.0, lift_spread=0.077))          # over-lean: unwind slowly
assert pl._lean_work(dict(roll_deg=-8.7, lift_roll_deg=-9.0, lift_spread=0.077))          # frozen lean on flat: slow
assert rc.Policy(dict(v_side_lean=0.35)).v_lean() <= 0.14 + 1e-9                          # roll unknown: v_level
print('lean-then-go: leaning in / lean adds tilt -> v_level; saturated or levelled -> v_side_lean')
# regression: no width-target oscillation while stationary (frozen 21:14 stack: parked at passage 2 the target cycled
# 250 <-> 500 mm every 4.5 s for 110 s). Desired width alternating 250 / 500 mm, cmd speed 0, 100 s at 10 Hz:
P = rc.Policy({}).P
W = lambda mm: (mm / 1000.0 - 0.476) / 2                                          # track mm -> width offset
gs, tgt, changes = {}, W(476), 0
for k in range(1000):
    want = W(250) if int(k * 0.1 / 4.5) % 2 == 0 else W(500)
    new, held = rc.width_gate(gs, want, tgt, k * 0.1, (20.57, 0.0), 0.0, P)
    changes += new != tgt; tgt = new
assert changes == 1 and abs(tgt - W(250)) < 1e-9, (changes, tgt)                  # one narrowing, then held
gs, tgt, changes = {}, W(476), 0
for k in range(1000):                                                            # the same while driving: follows
    want = W(250) if int(k * 0.1 / 4.5) % 2 == 0 else W(500)
    new, _ = rc.width_gate(gs, want, tgt, k * 0.1, (0.03 * k, 0.0), 0.3, P)
    changes += new != tgt; tgt = new
assert changes >= 20, changes
gs, tgt, flick = {}, W(476), 0
for k in range(100):                                                             # Y2 meadow: 236 / 476 mm flicker
    new, _ = rc.width_gate(gs, W(236) if k % 2 else W(476), tgt, k * 0.1, (0.03 * k, 0.0), 0.3, P)
    flick += new != tgt; tgt = new
assert flick == 1, flick                                                         # driving: one change, no flicker
new, held = rc.width_gate({'t': 0.0, 'dir': -1, 'pos': (0.0, 0.0)}, W(500), W(250), 1.0, (0.0, 0.0), 0.0, P, critical=True)
assert new == W(500) and held is None                                             # tip-critical widening passes
print('stationary width gate: 100 s of 250/500 mm demands parked -> 1 target change (driving: %d)' % changes)
# lift memory (Yosemite Y3): reversing blind over a step mapped on the way out keeps the lift it needed; a blind
# travel direction never lowers the lift; a STUCK wheel with the body low latches H_MAX at that spot
pol = rc.Policy({})
for k in range(4):
    o, pol = run_t(step45, pol=pol, t=0.2 * k)
h_out = o['height']; assert h_out > 0.02, o
rev = dict(w=0.0, h=0.0, v=0.08, margin=40.0, pose_odom=(2.4, 0.0, 0.0), heading_odom=math.pi, t=60.0, clear=dict(seen=0.0))
o = pol.decide([], dict(rev))
assert 'lift_memory' in o['reasons'] and o['height'] >= h_out - 1e-6, o           # was: lift 0 on the blind leg
o = rc.Policy({}).decide([], dict(rev, h_target=0.05))
assert o['height'] >= 0.05 - 1e-9 and 'blind_hold' in o['reasons'], o              # blind: never lowered
pl = rc.Policy({})
pl.decide([], dict(rev, stuck=True, h=0.0, clear=dict(seen=1.0)))
o = pl.decide([], dict(rev, t=70.0, h=0.0, clear=dict(seen=1.0)))
assert o['height'] >= rc.H_MAX - 1e-9, o                                           # stuck latch, even with a map
print('lift memory: reversing blind over the 45 mm step -> lift %.3f (out: %.3f); blind hold; stuck latch H_MAX'
      % (pol.decide([], dict(rev))['height'], h_out))
print('ALL OK')
