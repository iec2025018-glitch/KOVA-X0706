#!/usr/bin/env python3
"""Effective wheel radius from encoder counts vs a measured travel.  Procedure: docs/CALIBRATION.md section 5.

  run   --session S [--distance 1.5] [--speed 0.15] [--no-return]
        drive straight forward (and back), still before / after: lidar scans + /joint_states (wheel angles)
  push  --session S [--duration 30]
        wheels coasting (motor drivers disabled), YOU push the robot straight along a wall / tape line; per-wheel
        radii are only meaningful in this mode (powered wheels all follow the same speed command)
  solve --session S [--lidar S/lidar.yaml] [--tape D[,D2]] [--counts-per-rev 827]
        travel from lidar scan matching (ICP of the still scans) or from the tape (m); r_i = travel_i / wheel angle_i
Output wheel_radius.yaml: per-wheel and mean effective radius -> swerve_driver / swerve_odometry wheel_radius(_radii),
sim wheel contact radius (URDF wheel_radius) and the encoder check (counts per wheel rev implied by the nominal radius).
"""
import argparse
import math
import os

import numpy as np

from masqiller_calibration import results
from masqiller_calibration.geom import se2, se2_params
from masqiller_calibration.lidar import ICP_MIN_RANGE, Icp2D, mean_scan, to_xy
from masqiller_calibration.nominal import NAMES, WHEEL_COUNTS_PER_REV, module_xy, sensor_joint, wheel_radius_nominal
from masqiller_calibration.rosio import JS_NAMES, WHEEL, WIDTH, Session, js_arrays, scans_to_arrays


def make_node(a):
    from masqiller_calibration.rosio import CalibNode
    return CalibNode('calib_wheel_radius', sim_time=a.sim_time or None, imu_topics={}, scan_topic=a.scan_topic)


def still(node, s, name, dur):
    rec = node.record(dur)
    arr = scans_to_arrays(rec.get('scan', [])); arr.update(js_arrays(rec.get('js', [])))
    s.save(name, arr, dict(kind='still'))


def run(a):
    s = Session(a.session); node = make_node(a); node.wait_for(['scan', 'js'])
    node.stop(1.0)
    still(node, s, 'wr_still_0', a.still)
    # drive (recorded) - the driver ramps at 0.6 m/s^2, so add the ramp time
    dur = a.distance / a.speed + a.speed / 0.6
    rec = node.record(0.0)
    node.recording = True
    for k in node.buf:
        node.buf[k] = []
    node.drive(a.speed, 0.0, 0.0, dur, settle=2.0)
    node.recording = False
    arr = js_arrays(node.buf.get('js', [])); s.save('wr_drive_1', arr, dict(kind='drive', speed=a.speed, dur=dur))
    still(node, s, 'wr_still_1', a.still)
    if not a.no_return:
        node.recording = True
        for k in node.buf:
            node.buf[k] = []
        node.drive(-a.speed, 0.0, 0.0, dur, settle=2.0)
        node.recording = False
        s.save('wr_drive_2', js_arrays(node.buf.get('js', [])), dict(kind='drive', speed=-a.speed, dur=dur))
        still(node, s, 'wr_still_2', a.still)
    del rec
    print('recorded', s.names('wr_'))


def push(a):
    s = Session(a.session); node = make_node(a); node.wait_for(['js'])
    input('Disable the drive motors (coast), robot still. Press Enter ')
    still(node, s, 'wr_still_0', a.still)
    input(f'Push the robot straight ahead (keep it on the line), stop, keep still. Press Enter when ready to record ')
    still(node, s, 'wr_still_1', a.still)
    print('recorded')


def mean_js(arr):
    return np.nanmean(arr['js_p'], axis=0)


def solve(a):
    s = Session(a.session)
    stills = [n for n in s.names('wr_still_')]
    nominal_r = wheel_radius_nominal()
    lid = results.read(a.lidar) if a.lidar else dict(xyz=sensor_joint('laser_link_joint')['xyz'], rpy=[0, 0, 0])
    T_bl = se2(lid['xyz'][0], lid['xyz'][1], lid['rpy'][2]); T_lb = np.linalg.inv(T_bl)
    tapes = [float(v) for v in a.tape.split(',')] if a.tape else []
    legs = []
    for k in range(1, len(stills)):
        A, _ = s.load(stills[k - 1]); B, _ = s.load(stills[k])
        pa, pb = mean_js(A), mean_js(B)
        wi = [JS_NAMES.index(w) for w in WHEEL]
        dth = pb[wi] - pa[wi]
        width = float(np.nanmean([pa[JS_NAMES.index(WIDTH[0])], pa[JS_NAMES.index(WIDTH[1])]]))
        if tapes:
            D = tapes[k - 1]; dbody = np.array([D * np.sign(np.mean(dth)), 0.0, 0.0]); src = 'tape'
        else:
            meta = A['scan_meta']
            ra, rb = mean_scan(A['scan_r'], meta), mean_scan(B['scan_r'], meta)
            Pa, _, _ = to_xy(ra, meta, min_range=ICP_MIN_RANGE); Pb, _, _ = to_xy(rb, meta, min_range=ICP_MIN_RANGE)
            icp = Icp2D(Pa)
            guess = (np.mean(dth) * nominal_r, 0.0, 0.0)        # lidar moves ~ the body travel
            x, st = icp.align(Pb, init=guess, iters=60)
            T_body = T_bl @ se2(*x) @ T_lb                    # body pose B in body frame A
            dbody = se2_params(T_body); src = 'lidar'
        # each wheel's travel (straight leg): module point displacement
        P = module_xy(width)
        c, sn = math.cos(dbody[2]), math.sin(dbody[2])
        Rm = np.array([[c, -sn], [sn, c]])
        travel = np.array([np.linalg.norm(dbody[:2] + Rm @ p - p) for p in P])
        r = travel / np.abs(dth)
        legs.append(dict(leg=f'{stills[k - 1]}->{stills[k]}', source=src, body_dx=dbody[0], body_dy=dbody[1],
                         body_dyaw_deg=math.degrees(dbody[2]), wheel_angle_rad=dth, travel_m=travel, radius_m=r))
        print(f'{stills[k - 1]} -> {stills[k]} ({src}): body ({dbody[0]:+.4f}, {dbody[1]:+.4f}) m, yaw {math.degrees(dbody[2]):+.3f} deg; '
              f'wheel angles {np.round(dth, 3)} rad -> r {np.round(r * 1000, 3)} mm')
    R = np.array([l['radius_m'] for l in legs])
    r_wheel = R.mean(0); r_mean = float(R.mean())
    spread = float(R.std(0).max()) if len(R) > 1 else float('nan')
    out = dict(tool='wheel_radius', wheel_radius=r_mean, wheel_radii=dict(zip(NAMES, r_wheel)),
               leg_to_leg_std_m=spread, nominal_radius=nominal_r, ratio_to_nominal=r_mean / nominal_r,
               encoder_counts_per_rev_if_radius_nominal=WHEEL_COUNTS_PER_REV * nominal_r / r_mean,
               legs=legs, note='powered drive: per-wheel values mostly reflect slip; use `push` for per-wheel radii')
    path = a.out or os.path.join(s.path, 'wheel_radius.yaml')
    results.write(path, out, 'calib_wheel_radius.py solve')
    print(f'effective wheel radius {r_mean * 1000:.3f} mm (nominal {nominal_r * 1000:.1f}, x{r_mean / nominal_r:.4f}); per wheel '
          f'{np.round(r_wheel * 1000, 3)} mm; leg-to-leg std {spread * 1000:.3f} mm -> {path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['run', 'push', 'solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--distance', type=float, default=1.5)
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--still', type=float, default=5.0)
    ap.add_argument('--no-return', action='store_true')
    ap.add_argument('--lidar', default='', help='lidar.yaml (calibrated laser_link_joint); default nominal')
    ap.add_argument('--tape', default='', help='measured travel per leg (m), comma separated; replaces the lidar')
    ap.add_argument('--counts-per-rev', type=float, default=WHEEL_COUNTS_PER_REV)
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    {'run': run, 'push': push, 'solve': solve}[a.cmd](a)


if __name__ == '__main__':
    main()
