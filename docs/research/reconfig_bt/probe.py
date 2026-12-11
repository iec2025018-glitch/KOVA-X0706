#!/usr/bin/env python3
"""Capability probe for the D2 policy rules (validation_courses, real-motor model, stability guard on).

Which C3 steps / C4 ditch can the robot cross at lift 0 vs 80 mm, what does a 20 deg side slope do narrow+high vs home,
does the 560 mm gap pass at w = -0.09. One sim; the robot is teleported to each course start.
Env: TRIALS (comma list of names below; default all), OUT (csv), MOTORS (comma list of motor_model.yaml variants;
default: the spawn's variant (label m330), then jgb37_520_12v_330rpm_eta06: the spawn's motor_model node is stopped
by verified PID and a new one started with that variant, so the catalogue eta 0.297 and a physical eta 0.6 bound the band)

11 Dec side-slope fix (probe1 side rows invalid: narrow+80 mm rolled over 108 deg before moving, home slid off the board
onto the floor during the settle). The C2 START pose is a LEVEL drop from >= 120 mm above the uphill wheels (downhill
wheels ~0.3 m), sized for the home track; narrow configurations tip over on that landing (also seen in the
load-balancing study: side_15/20_narrow roll 105-180 deg at rest). Now: (1) after every width change the modules are
re-aligned to 0 deg (the driver's width feed-forward leaves them at +-90 deg, holding the last angle at zero speed),
(2) side trials are placed ON the board: roll = slope, base_footprint at the contact plane + lift along the body z,
10 mm clearance, (3) a placement check after the settle (on the board, roll within 5 deg of the slope, no wheel at
floor level) prints PLACE and fails the row instead of driving, (4) a per-trial trace in traces/probe_<TAG>_<motor>_
<trial>.csv (pose, wheel heights, width, lifts, steering, wheel speeds, guard) so a non-moving row can be diagnosed.

11 Dec (probe4) fixes after the probe3 review:
 - BMS latch: in probe3 the spawn's motor model cut its battery (phantom wheel load, fixed in motor_model.py) between
   side20_narrow_h80 and side20_home_h0; every later m330 row had no drive (x 0.0 / 0.002 / 0.0) while the fresh
   eta06 node drove the same rows. Now a cut found before a trial restarts the motor model (same variant, fresh
   battery) and a cut DURING a trial makes the row outcome 'bms_cut' (invalid, never ok). Column 'outcome' added.
 - side placement: narrow + 80 mm on the 20 deg board rests STATIC at body roll 26.4 deg (probe3, both motors, 3 s
   unchanged; 15 deg board: 19.8). That is the sprung suspension leaning ~0.32 x slope on the downhill springs, not a
   bad placement and not a tip (URDF tip model, sprung: narrow + 80 mm tips at 23.5 deg SLOPE). The old check
   (|roll - slope| < 5) failed it. Placement is now: on the board, no wheel at floor level, roll settled (< 0.3 deg
   change over the last 1 s of the settle), roll - slope in [-3, +10] (lean) and roll < 45. If the stability guard
   already says 'stop' at rest (its body-roll margin was -2.9 deg here) the row is driven anyway (the guard holds it)
   and its outcome is 'guard_stop': an expected stop beyond the guard limit, not a placement failure.
 - tip / fall / off-course: a row is ok only if peak |pitch| < 35 and peak |roll| < max(35, slope + 15) deg and the
   robot stays on the course. slope5 eta06 in probe3 drove over the free top edge of the 5 deg board (x 2.215),
   pitched to 90 deg and still counted (x > 1.7). Slope rows now stop driving once x >= 1.85 (front wheels ~0.2 m
   short of the edge); x_end must stay < 2.215.
"""
import csv
import json
import math
import os
import sys
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rig import Rig, spin_bg, stop, C, motor_pids, restart_motor_model  # noqa: E402

BOARD_W = 1.22                                   # C2 board width (validation_courses generator)
TRACE_DIR = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'traces')


def align_modules(rig, secs=1.5):
    """steer all modules back to 0 deg with a creep command (2 mm/s, ~3 mm of travel), then stop."""
    rig.sleep(secs, lambda _: rig.cmd(0.002))
    rig.sleep(0.5, lambda _: rig.cmd())


def side_pose(y0, phi_deg, h, clearance=0.010):
    """pose of base_footprint resting on the C2 board (rolled phi about +x, rising toward +y, surface height at the
    lane centre y0 = BOARD_W / 2 sin phi): the contact plane through (y0, hmid), raised by the lift h along the body z
    axis (0, -sin phi, cos phi), plus a small vertical clearance. -> (y, z, roll)"""
    p = math.radians(phi_deg)
    hmid = BOARD_W / 2 * math.sin(p)
    return y0 - h * math.sin(p), hmid + h * math.cos(p) + clearance, p

OUT = os.environ.get('OUT', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'results', 'probe.csv'))
MOTORS = [m for m in os.environ.get('MOTORS', 'spawn,jgb37_520_12v_330rpm_eta06').split(',') if m]
LABEL = {'spawn': 'm330', 'jgb37_520_12v_330rpm_eta06': 'm330_eta06'}


def swap_motor(variant, name=None):
    """stop the running motor_model (verified PIDs, our domain + partition) and start one with `variant`
    ('' = the yaml default, as the spawn's node)"""
    return restart_motor_model(variant, name or f'motor_{LABEL.get(variant, variant or "m330")}')


SLOPE_EDGE = 1.0 + 1.22 * math.cos(math.radians(5.0))   # C1 slope boards: low edge x 1.0, free top edge (drop)
SLOPE_STOP_X = 1.85                                       # stop driving here: front wheels ~0.2 m short of the edge
# name: (start x, y, z, width, lift, vx, seconds, kind, param)
TRIALS = {
    'step30_h0': (0.0, -2.5, 0.12, 0.0, 0.0, 0.2, 14, 'step', 0.030),
    'step45_h0': (0.0, -5.0, 0.12, 0.0, 0.0, 0.2, 14, 'step', 0.045),
    'step45_h80': (0.0, -5.0, 0.12, 0.0, 0.08, 0.2, 14, 'step', 0.045),
    'step60_h0': (0.0, -7.5, 0.12, 0.0, 0.0, 0.2, 14, 'step', 0.060),
    'step60_h80': (0.0, -7.5, 0.12, 0.0, 0.08, 0.2, 14, 'step', 0.060),
    'ditch120_h0': (0.0, -12.5, 0.18, 0.0, 0.0, 0.2, 11, 'ditch', 0.06),
    'ditch120_h80': (0.0, -12.5, 0.18, 0.0, 0.08, 0.2, 11, 'ditch', 0.06),
    'side20_narrow_h80': (0.0, 20.0, 0.415, -0.12, 0.08, 0.3, 5, 'side', 20.0),
    'side20_home_h0': (0.0, 20.0, 0.415, 0.0, 0.0, 0.3, 5, 'side', 20.0),
    'side15_narrow_h80': (0.0, 17.5, 0.342, -0.12, 0.08, 0.3, 5, 'side', 15.0),
    'gap560_w-090': (0.0, -22.5, 0.12, -0.09, 0.0, 0.2, 14, 'gap', 0.560),
    'slope5_h0': (0.0, 2.5, 0.12, 0.0, 0.0, 0.3, 8, 'slope', 5.0),
}


def main():
    names = [n for n in os.environ.get('TRIALS', ','.join(TRIALS)).split(',') if n]
    rclpy.init()
    rig = Rig('reconf_probe')
    from std_msgs.msg import String as _S
    MS = {}                                       # latest /motor_model/state (temperatures, battery, BMS, limits)

    def _on_ms(m):
        try:
            MS.update(json.loads(m.data))
        except ValueError:
            pass
    rig.create_subscription(_S, '/motor_model/state', _on_ms, 10)
    spin_bg(rig)
    t_end = time.time() + 120
    while (rig.gt() is None or not rig.js) and time.time() < t_end:
        time.sleep(0.5)
    new = not os.path.exists(OUT)
    f = open(OUT, 'a', newline='')
    w = csv.writer(f)
    if new:
        w.writerow(['motor', 'trial', 'kind', 'param', 'width', 'lift', 'x_end', 'y_drift', 'progress_ok', 'peak_roll_deg',
                    'peak_pitch_deg', 'min_margin_deg', 'guard_states', 'max_front_wheel_z', 'min_wheel_z', 'wall_s',
                    'outcome'])
    own = None
    for mv in MOTORS:
      MOTOR = LABEL.get(mv, mv)
      if mv != 'spawn':
        stop(own)
        own = swap_motor(mv)
        rig.sleep(3.0, lambda _: rig.cmd())
        print('MOTOR', mv, 'pids', motor_pids(), flush=True)
      for n in names:
          x, y, z, wd, h, vx, sec, kind, prm = TRIALS[n]
          w0 = time.time()
          rig.cmd()
          if rig.battery()[2]:                       # latched BMS cut (11 Dec probe3): fresh motor model, same variant
              print('BMS CUT before', MOTOR, n, rig.battery(), '-> motor model restarted', flush=True)
              stop(own)
              rig.ms = {}
              own = swap_motor('' if mv == 'spawn' else mv)
              t_w = time.time()
              while not rig.ms and time.time() - t_w < 60:
                  time.sleep(0.2)
              rig.sleep(3.0, lambda _: rig.cmd())
          rig.set_pose(-3.0, y, 0.15 + max(rig.lifts()), 0.0)          # park off the course while reconfiguring (flat floor)
          rig.sleep(1.0)
          rig.set_config(wd, h)
          align_modules(rig)
          if kind == 'side':
              ys, zs, roll0 = side_pose(y, prm, h)
              rig.set_pose(x, ys, zs, 0.0, roll0)
          else:
              rig.set_pose(x, y, z + h, 0.0)             # base_footprint is the lift-0 contact plane
          rig.sleep(4.0, lambda _: rig.cmd())
          g0 = rig.gt()
          st = dict(roll=0.0, pitch=0.0, margin=90.0, states=set(), fz=-9.0, minz=9.0, bms=False, stopped_at=None)
          placed = True
          guard0 = None
          if kind == 'side':
              rig.sleep(1.0, lambda _: rig.cmd())
              g1 = rig.gt()
              wh0 = rig.wheels() or [(0, 0, 0)] * 4
              r0, r1 = math.degrees(g0['rpy'][0]), math.degrees(g1['rpy'][0])
              lean = r1 - prm
              settled = abs(r1 - r0) < 0.3
              placed = (settled and -3.0 <= lean <= 10.0 and abs(r1) < 45.0 and min(p[2] for p in wh0) > 0.06
                        and abs(g1['y'] - y) < 0.10)
              guard0 = rig.guard_state
              g0 = g1
              print('PLACE', MOTOR, n, 'ok' if placed else 'FAILED', f'roll {r1:.1f} (slope {prm}, lean {lean:+.1f},',
                    f'settled {settled})', f'y {g1["y"] - y:+.3f}', 'wheel z', [round(p[2], 3) for p in wh0],
                    f'guard {guard0} margin {rig.margin}', flush=True)
          os.makedirs(TRACE_DIR, exist_ok=True)
          tf_ = open(os.path.join(TRACE_DIR, f"probe_{os.environ.get('TAG', 'x')}_{MOTOR}_{n}.csv"), 'w', newline='')
          tw = csv.writer(tf_)
          tw.writerow(['t', 'x', 'y', 'z', 'roll', 'pitch', 'wz_fl', 'wz_fr', 'wz_rl', 'wz_rr', 'wl', 'wr']
                      + [f'lift_{c}' for c in C] + [f'steer_{c}' for c in C] + [f'wvel_{c}' for c in C]
                      + [f'weff_{c}' for c in C] + ['margin', 'guard', 'temp_c_max', 'v_batt', 'bms_cut', 'n_limited'])
          t_tr = rig.now()

          def trace():
              g = rig.gt()
              if not g:
                  return
              wh = rig.wheels() or [(None, None, None)] * 4
              js = rig.js
              tw.writerow([round(rig.now() - t_tr, 2), round(g['x'], 4), round(g['y'], 4), round(g['z'], 4),
                           round(math.degrees(g['rpy'][0]), 2), round(math.degrees(g['rpy'][1]), 2)]
                          + [None if p[2] is None else round(p[2], 4) for p in wh]
                          + [round(v, 4) for v in rig.width()] + [round(v, 4) for v in rig.lifts()]
                          + [round(js.get(f'{c}_steer_joint', (math.nan,))[0], 3) for c in C]
                          + [round(js.get(f'{c}_wheel_joint', (0, math.nan))[1], 3) for c in C]
                          + [round(js.get(f'{c}_wheel_joint', (0, 0, math.nan))[2], 3) for c in C]
                          + [None if rig.margin is None else round(rig.margin, 2), rig.guard_state,
                             max(MS.get('temp_c') or [math.nan]), MS.get('v_batt'), MS.get('bms_cut'),
                             sum(1 for v in (MS.get('limited') or []) if v)])

          def cb(_):
              g = rig.gt()
              if kind == 'slope' and g and (st['stopped_at'] is not None or g['x'] >= SLOPE_STOP_X):
                  st['stopped_at'] = st['stopped_at'] or round(g['x'], 3)
                  rig.cmd()                              # crest: do not drive over the free top edge
              else:
                  rig.cmd(vx)
              if rig.battery()[2]:
                  st['bms'] = True
              if g:
                  st['roll'] = max(st['roll'], abs(math.degrees(g['rpy'][0])))
                  st['pitch'] = max(st['pitch'], abs(math.degrees(g['rpy'][1])))
              if rig.margin is not None:
                  st['margin'] = min(st['margin'], rig.margin)
              if rig.guard_state:
                  st['states'].add(rig.guard_state)
              wh = rig.wheels()
              if wh:
                  st['fz'] = max(st['fz'], min(wh[0][2], wh[1][2]))
                  st['minz'] = min(st['minz'], min(p[2] for p in wh))
              trace()

          def cb_stop(_):
              rig.cmd()
              trace()
          if placed:
              rig.sleep(sec, cb)
          else:
              rig.sleep(1.0, cb_stop)                    # do not drive a robot that is not on the board
          rig.sleep(2.0, cb_stop)
          tf_.close()
          g = rig.gt()
          # side: the robot must stay ON the board (no wheel down at floor level, small downhill drift); before
          # 11 Dec 10:20 a robot that slid off the board onto the floor and drove 1.2 m along it counted as a pass
          reached = {'step': g['x'] > 2.2, 'ditch': g['x'] > 1.6,
                     'side': placed and g['x'] - g0['x'] > 1.2 and st['minz'] > 0.06 and abs(g['y'] - y) < 0.25,
                     'gap': g['x'] > 2.2, 'slope': 1.7 < g['x'] < SLOPE_EDGE}[kind]
          # a tip / fall is never a pass (probe3 slope5 eta06: over the edge, pitch 90 deg, counted ok)
          roll_lim = max(35.0, (prm if kind == 'side' else 0.0) + 15.0)
          tipped = st['pitch'] >= 35.0 or st['roll'] >= roll_lim
          if rig.battery()[2]:
              st['bms'] = True
          ok = reached and not tipped and not st['bms']
          if st['bms']:
              outcome = 'bms_cut'                        # no drive power: invalid row
          elif not placed:
              outcome = 'place_failed'
          elif tipped:
              outcome = 'tip'
          elif ok:
              outcome = 'ok'
          elif guard0 == 'stop' or (kind == 'side' and 'stop' in st['states'] and g['x'] - g0['x'] < 0.05):
              outcome = 'guard_stop'                     # beyond the guard's limit at rest: expected stop
          else:
              outcome = 'fail'
          row = [MOTOR, n, kind, prm, wd, h, round(g['x'], 3), round(g['y'] - y, 3), int(ok), round(st['roll'], 1),
                 round(st['pitch'], 1), round(st['margin'], 1), '|'.join(sorted(st['states'])), round(st['fz'], 3),
                 round(st['minz'], 3), round(time.time() - w0, 1), outcome]
          w.writerow(row); f.flush()
          print('ROW', row, flush=True)
    rig.cmd()
    stop(own)
    f.close()
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(0)                                          # no interpreter teardown (gz.transport / rclpy exit crashes)


if __name__ == '__main__':
    main()
