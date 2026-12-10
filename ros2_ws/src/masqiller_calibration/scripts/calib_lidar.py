#!/usr/bin/env python3
"""RPLIDAR A1M8 -> base_link extrinsics (laser_link_joint).  Procedure: docs/CALIBRATION.md section 4.

  square-record --session S [--duration 10]
        robot squared against a straight wall (default: both LEFT wheel faces touching it), still.
  square-solve  --session S [--wall left|right|front|rear] [--wall-distance D] [--second-wall front --second-distance D2]
        yaw from the wall direction; the lidar offset along the wall normal from the known wall distance.
  tilt-run      --session S [--incl prompt|topic|level]       (= calib_imu.py robot-run: level, spin, 4 lift tilts)
  tilt-solve    --session S [--base-height H] [--lidar-xy "x y"]
        the corner lifts tilt the chassis ~16 deg (pitch) / ~9.5 deg (roll), the scan plane then cuts the floor:
        roll, pitch, yaw of the lidar vs the chassis and the scan-plane height, from the floor lines + inclinometer.
  spin-solve    --session S        rotation centre of a spin in place, seen from the lidar (lever-arm check)
  solve         --session S [--out S/lidar.yaml]       combines square (yaw, offset) + tilt (roll, pitch, height)
"""
import argparse
import math
import os

import numpy as np

from masqiller_calibration import results
from masqiller_calibration.geom import gauss_newton, rpy_to_R, ransac_line
from masqiller_calibration.lidar import fit_rotation_centre, line_near, mean_scan, to_xy, track_poses
from masqiller_calibration.nominal import T_base, sensor_joint, wrap
from masqiller_calibration.rosio import Session, scans_to_arrays

WALL_NORMAL = {'left': (0.0, 1.0), 'right': (0.0, -1.0), 'front': (1.0, 0.0), 'rear': (-1.0, 0.0)}
# default wall distance from base_link: wheel outer face (steering axis y 0.238 + half wheel width 0.015) / wheel front
DEFAULT_WALL = {'left': 0.253, 'right': 0.253, 'front': 0.1403 + 0.040, 'rear': 0.1403 + 0.040}


def make_node(a):
    from masqiller_calibration.rosio import CalibNode
    return CalibNode('calib_lidar', sim_time=a.sim_time or None, imu_topics={}, scan_topic=a.scan_topic, js_topic=None)


def square_record(a):
    s = Session(a.session); node = make_node(a); node.wait_for(['scan'])
    rec = node.record(a.duration)
    s.save('square', scans_to_arrays(rec['scan']), dict(kind='square', duration=a.duration))
    print(f'{len(rec["scan"])} scans saved')


def wall_line(arr, side, max_range):
    meta = arr['scan_meta']; m = mean_scan(arr['scan_r'], meta)
    P, _a, _r = to_xy(m, meta)
    bearing = math.atan2(WALL_NORMAL[side][1], WALL_NORMAL[side][0])
    return line_near(P, bearing, half_width_deg=55.0, max_range=max_range, thresh=0.02), len(arr['scan_r'])


def square_solve(a):
    s = Session(a.session); arr, _m = s.load('square')
    res, nscan = wall_line(arr, a.wall, a.max_range)
    if res is None:
        raise SystemExit('wall not found')
    n_L, d_L, rms, npts = res
    nB = np.array(WALL_NORMAL[a.wall]); dB = a.wall_distance if a.wall_distance is not None else DEFAULT_WALL[a.wall] + a.gap
    yaw = wrap(math.atan2(nB[1], nB[0]) - math.atan2(n_L[1], n_L[0]))
    off_n = dB - d_L                               # lidar position along the wall normal (body frame)
    nom = sensor_joint('laser_link_joint')
    xyz = np.array(nom['xyz'], float)
    if abs(nB[1]) > 0.5:
        xyz[1] = off_n * nB[1]
    else:
        xyz[0] = off_n * nB[0]
    # direction precision: lateral rms / sqrt(N points) over the line length
    sig_yaw = rms / math.sqrt(max(npts, 1)) / max(0.3, d_L)
    out = dict(yaw=yaw, yaw_deg=math.degrees(yaw), sigma_yaw_deg=math.degrees(sig_yaw), wall=a.wall, wall_distance=dB,
               lidar_to_wall=d_L, offset_along_normal=off_n, line_rms_m=rms, line_points=npts, scans=nscan)
    if a.second_wall:
        r2, _ = wall_line(arr, a.second_wall, 6.0)
        if r2 is not None:
            n2, d2, rms2, np2 = r2
            nB2 = np.array(WALL_NORMAL[a.second_wall])
            if a.second_distance is not None:
                o2 = a.second_distance - d2
                if abs(nB2[0]) > 0.5:
                    xyz[0] = o2 * nB2[0]
                else:
                    xyz[1] = o2 * nB2[1]
                out['second_offset_along_normal'] = o2
            out['orthogonality_check_deg'] = math.degrees(wrap(math.atan2(n2[1], n2[0]) - math.atan2(n_L[1], n_L[0])))
    out['xyz_from_square'] = xyz
    results.write(os.path.join(s.path, 'lidar_square.yaml'), out, 'calib_lidar.py square-solve')
    print(f'square: lidar yaw {math.degrees(yaw):+.3f} deg (+-{math.degrees(sig_yaw):.3f}), wall at {d_L:.4f} m '
          f'-> lidar {"y" if abs(nB[1]) > 0.5 else "x"} {off_n:+.4f} m  (line rms {rms * 1000:.1f} mm, {npts} pts, {nscan} scans)')


def floor_line(ref, tilt, meta):
    """points where the tilted scan is >= 0.1 m shorter than the level reference (or new) -> floor intersection line."""
    ok_t = np.isfinite(tilt) & (tilt > max(meta[2], 0.5)) & (tilt < meta[3])
    newer = ok_t & (~np.isfinite(ref) | (tilt < ref - 0.10))
    P, _a, _r = to_xy(np.where(newer, tilt, np.nan), meta)
    if len(P) < 20:
        return None
    res = ransac_line(P, thresh=0.06, iters=400, min_inliers=20)
    return res


def tilt_solve(a):
    s = Session(a.session)
    states = {}
    for n in s.names('static_'):
        arr, m = s.load(n)
        if len(arr.get('scan_r', [])) == 0:
            continue
        states[m['name']] = (arr, m)
    if 'level' not in states:
        raise SystemExit('no level state in the session')
    ref_arr, _ = states['level']; meta = ref_arr['scan_meta']; ref = mean_scan(ref_arr['scan_r'], meta)
    nom = sensor_joint('laser_link_joint')
    lxy = [float(v) for v in a.lidar_xy.split()] if a.lidar_xy else nom['xyz'][:2]
    obs = []
    for name, (arr, m) in states.items():
        if name.startswith('level'):
            continue
        tilt = mean_scan(arr['scan_r'], meta)
        res = floor_line(ref, tilt, meta)
        if res is None:
            print(f'  {name}: no floor line'); continue
        n, d, rms, inl = res
        lifts = m.get('lifts') or [0, 0, 0, 0]
        obs.append(dict(name=name, n=n, d=d, rms=rms, npts=int(inl.sum()), roll=m['roll'], pitch=m['pitch'],
                        lift_mean=float(np.mean(lifts))))
        print(f'  {name}: floor line at {d:.3f} m, bearing {math.degrees(math.atan2(n[1], n[0])):+.2f} deg, '
              f'{int(inl.sum())} pts, rms {rms * 1000:.1f} mm; chassis roll {math.degrees(m["roll"]):+.2f} pitch {math.degrees(m["pitch"]):+.2f}')
    if len(obs) < 2:
        raise SystemExit('need >= 2 tilt states with a floor line')
    h_base0 = a.base_height

    def predict(x, o):
        r, p, y, H0 = x
        R_wb = rpy_to_R(o['roll'], o['pitch'], 0.0); R_bl = rpy_to_R(r, p, y)
        t_bl = np.array([lxy[0], lxy[1], 0.0])          # lidar z enters through H0 (height of the scan plane at lift 0)
        H = H0 + o['lift_mean'] + (R_wb @ t_bl)[2] + (R_wb[2, 2] - 1.0) * (H0 - h_base0)
        u = (R_wb @ R_bl).T @ np.array([0, 0, 1.0])
        nxy = math.hypot(u[0], u[1])
        return np.array([-u[0], -u[1]]) / nxy, H / nxy

    def resid(x):
        r = []
        for o in obs:
            n_p, d_p = predict(x, o)
            ang = wrap(math.atan2(o['n'][1], o['n'][0]) - math.atan2(n_p[1], n_p[0]))
            r += [ang * o['d'] / 0.01, (o['d'] - d_p) / 0.01]     # both in units of ~1 cm at the floor line
        return np.array(r)
    x0 = np.array([0.0, 0.0, 0.0, h_base0 + nom['xyz'][2]])
    x, cov, r = gauss_newton(resid, x0)
    sig = np.sqrt(np.diag(cov))
    out = dict(roll=x[0], pitch=x[1], yaw=x[2], roll_deg=math.degrees(x[0]), pitch_deg=math.degrees(x[1]), yaw_deg=math.degrees(x[2]),
               sigma_deg=np.degrees(sig[:3]), scan_plane_height_lift0_m=x[3], sigma_height_m=sig[3],
               base_height_used_m=h_base0, z_in_base_m=x[3] - h_base0, states=[o['name'] for o in obs],
               residual_rms_cm=float(np.sqrt(np.mean(r ** 2))))
    results.write(os.path.join(s.path, 'lidar_tilt.yaml'), out, 'calib_lidar.py tilt-solve')
    print(f'tilt: lidar roll {math.degrees(x[0]):+.3f} pitch {math.degrees(x[1]):+.3f} yaw {math.degrees(x[2]):+.3f} deg '
          f'(1 sigma {np.round(np.degrees(sig[:3]), 3)}), scan plane {x[3]:.4f} m above floor at lift 0 '
          f'-> z in base_link {x[3] - h_base0:.4f} m (base height {h_base0:.4f}); residual {out["residual_rms_cm"]:.2f}')


def spin_solve(a):
    s = Session(a.session); arr, _m = s.load('motion_spin')
    meta = arr['scan_meta']; R = arr['scan_r']
    poses, rms = track_poses(R, meta)
    C, q, fit = fit_rotation_centre(poses)
    nom = sensor_joint('laser_link_joint')
    # if the body spins about base_link's origin, q = R(-yaw) (-t_xy)
    t = np.array(nom['xyz'][:2]); yaw = wrap(math.atan2(-t[1], -t[0]) - math.atan2(q[1], q[0]))
    turned = math.degrees(np.nanmax(np.abs(np.unwrap(poses[np.isfinite(poses[:, 2]), 2]))))
    out = dict(rotation_centre_in_laser=q, lever_arm_m=float(np.linalg.norm(q)), nominal_lever_arm_m=float(np.linalg.norm(t)),
               yaw_if_centre_is_base_origin_deg=math.degrees(yaw), fit_rms_m=fit, turned_deg=turned,
               icp_rms_median_m=float(np.nanmedian(rms)))
    results.write(os.path.join(s.path, 'lidar_spin.yaml'), out, 'calib_lidar.py spin-solve (check only)')
    print(f'spin: rotation centre in laser frame {np.round(q, 4)} m (|q| {np.linalg.norm(q):.4f}, nominal {np.linalg.norm(t):.4f}), '
          f'fit rms {fit * 1000:.1f} mm, turned {turned:.0f} deg; yaw if centred on base_link {math.degrees(yaw):+.2f} deg (weak)')


def solve(a):
    s = Session(a.session)
    nom = sensor_joint('laser_link_joint')
    xyz = np.array(nom['xyz'], float); rpy = np.zeros(3); src = {}
    sq = os.path.join(s.path, 'lidar_square.yaml'); tl = os.path.join(s.path, 'lidar_tilt.yaml')
    if os.path.exists(tl):
        t = results.read(tl); rpy[:] = [t['roll'], t['pitch'], t['yaw']]; xyz[2] = t['z_in_base_m']
        src.update(roll='tilt', pitch='tilt', yaw='tilt', z='tilt')
    if os.path.exists(sq):
        q = results.read(sq)
        rpy[2] = q['yaw'] if not os.path.exists(tl) or a.yaw_from == 'square' else rpy[2]
        if a.yaw_from == 'square' or not os.path.exists(tl):
            src['yaw'] = 'square'
        xyz[:2] = q['xyz_from_square'][:2]; src.update(xy='square (one axis) + nominal')
    out = dict(tool='lidar', joint='laser_link_joint', xyz=xyz, rpy=rpy, rpy_deg=np.degrees(rpy), sources=src,
               nominal=dict(xyz=nom['xyz'], rpy=nom['rpy']))
    path = a.out or os.path.join(s.path, 'lidar.yaml')
    results.write(path, out, 'calib_lidar.py solve: laser_link_joint')
    print(f'laser_link_joint: xyz {np.round(xyz, 4)} rpy {np.round(np.degrees(rpy), 3)} deg  sources {src} -> {path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['square-record', 'square-solve', 'tilt-run', 'tilt-solve', 'spin-solve', 'solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--duration', type=float, default=10.0)
    ap.add_argument('--wall', default='left', choices=list(WALL_NORMAL))
    ap.add_argument('--wall-distance', type=float, default=None)
    ap.add_argument('--gap', type=float, default=0.0, help='measured gap wheel face - wall (m)')
    ap.add_argument('--second-wall', default='', choices=['', *WALL_NORMAL])
    ap.add_argument('--second-distance', type=float, default=None)
    ap.add_argument('--max-range', type=float, default=1.5)
    ap.add_argument('--incl', default='prompt', choices=['prompt', 'topic', 'level'])
    ap.add_argument('--truth-topic', default=None)
    ap.add_argument('--base-height', type=float, default=0.12, help='base_link height above the floor at lift 0 (M2)')
    ap.add_argument('--lidar-xy', default='')
    ap.add_argument('--yaw-from', default='square', choices=['square', 'tilt'])
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    if a.cmd == 'tilt-run':
        from masqiller_calibration.rosio import CalibNode
        from masqiller_calibration.sequences import run_tilt_sequence
        node = CalibNode('calib_lidar', sim_time=a.sim_time or None, truth_topic=a.truth_topic)
        run_tilt_sequence(node, Session(a.session), incl_mode=a.incl)
        return
    {'square-record': square_record, 'square-solve': square_solve, 'tilt-solve': tilt_solve, 'spin-solve': spin_solve,
     'solve': solve}[a.cmd](a)


if __name__ == '__main__':
    main()
