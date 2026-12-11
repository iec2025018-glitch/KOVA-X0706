#!/usr/bin/env python3
"""Capability probe for the D2 policy rules (validation_courses, real-motor model, stability guard on).

Which C3 steps / C4 ditch can the robot cross at lift 0 vs 80 mm, what does a 20 deg side slope do narrow+high vs home,
does the 560 mm gap pass at w = -0.09. One sim; the robot is teleported to each course start.
Env: TRIALS (comma list of names below; default all), OUT (csv), MOTORS (comma list of motor_model.yaml variants;
default: the spawn's variant (label m330), then jgb37_520_12v_330rpm_eta06: the spawn's motor_model node is stopped
by verified PID and a new one started with that variant, so the catalogue eta 0.297 and a physical eta 0.6 bound the band)
"""
import csv
import math
import os
import sys
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rig import Rig, spin_bg, start, stop, ours  # noqa: E402

OUT = os.environ.get('OUT', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'results', 'probe.csv'))
MOTORS = [m for m in os.environ.get('MOTORS', 'spawn,jgb37_520_12v_330rpm_eta06').split(',') if m]
LABEL = {'spawn': 'm330', 'jgb37_520_12v_330rpm_eta06': 'm330_eta06'}


def motor_pids():
    out = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                cl = open(f'/proc/{d}/cmdline', 'rb').read()
            except OSError:
                continue
            if b'motor_model.py' in cl and b'ros2' not in cl.split(b'\0')[0] and ours(int(d)):
                out.append(int(d))
    return out


def swap_motor(variant):
    import signal
    for q in motor_pids():                     # the spawn's motor_model (our domain + partition only)
        try:
            os.kill(q, signal.SIGINT)
        except OSError:
            pass
    t0 = time.time()
    while motor_pids() and time.time() - t0 < 5:
        time.sleep(0.2)
    for q in motor_pids():
        try:
            os.kill(q, signal.SIGKILL)
        except OSError:
            pass
    return start(['ros2', 'run', 'swerve_sim_env', 'motor_model.py', '--ros-args', '-p', 'use_sim_time:=true',
                  '-p', f'variant:={variant}'], f'motor_{LABEL.get(variant, variant)}')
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
    spin_bg(rig)
    t_end = time.time() + 120
    while (rig.gt() is None or not rig.js) and time.time() < t_end:
        time.sleep(0.5)
    new = not os.path.exists(OUT)
    f = open(OUT, 'a', newline='')
    w = csv.writer(f)
    if new:
        w.writerow(['motor', 'trial', 'kind', 'param', 'width', 'lift', 'x_end', 'y_drift', 'progress_ok', 'peak_roll_deg',
                    'peak_pitch_deg', 'min_margin_deg', 'guard_states', 'max_front_wheel_z', 'min_wheel_z', 'wall_s'])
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
          rig.set_pose(-3.0, y, 0.15 + max(rig.lifts()), 0.0)          # park off the course while reconfiguring (flat floor)
          rig.sleep(1.0)
          rig.set_config(wd, h)
          rig.set_pose(x, y, z + h, 0.0)                 # base_footprint is the lift-0 contact plane
          rig.sleep(4.0, lambda _: rig.cmd())
          g0 = rig.gt()
          st = dict(roll=0.0, pitch=0.0, margin=90.0, states=set(), fz=-9.0, minz=9.0)

          def cb(_):
              rig.cmd(vx)
              g = rig.gt()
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
          rig.sleep(sec, cb)
          rig.sleep(2.0, lambda _: rig.cmd())
          g = rig.gt()
          # side: the robot must stay ON the board (no wheel down at floor level, small downhill drift); before
          # 11 Dec 10:20 a robot that slid off the board onto the floor and drove 1.2 m along it counted as a pass
          ok = {'step': g['x'] > 2.2, 'ditch': g['x'] > 1.6,
                'side': g['x'] - g0['x'] > 1.2 and st['minz'] > 0.06 and abs(g['y'] - y) < 0.25,
                'gap': g['x'] > 2.2, 'slope': g['x'] > 1.7}[kind]
          row = [MOTOR, n, kind, prm, wd, h, round(g['x'], 3), round(g['y'] - y, 3), int(ok), round(st['roll'], 1),
                 round(st['pitch'], 1), round(st['margin'], 1), '|'.join(sorted(st['states'])), round(st['fz'], 3),
                 round(st['minz'], 3), round(time.time() - w0, 1)]
          w.writerow(row); f.flush()
          print('ROW', row, flush=True)
    rig.cmd()
    stop(own)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
