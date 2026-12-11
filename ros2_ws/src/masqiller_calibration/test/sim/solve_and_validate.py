#!/usr/bin/env python3
"""Solve every calibration from a robot_session.py session with the same CLIs used on the real robot, merge, and
compare each estimate with the sim truth (truth_width.yaml + the noise means in masqiller_gazebo.xacro).

  solve_and_validate.py <session_dir> [truth.yaml] [--no-solve]

The sim stands in only for the measurements a person makes with a tape / feeler gauge / inclinometer:
  square gap (wheel face to wall), target board pose in base_link, chassis roll/pitch, base_link height above floor.
Writes <session>/validation.yaml and prints the truth-vs-estimate table.
"""
import json
import math
import os
import re
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.realpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, PKG)
from masqiller_calibration import results  # noqa: E402
from masqiller_calibration.geom import R_to_rpy, rpy_to_R  # noqa: E402
from masqiller_calibration.nominal import NAMES, joints  # noqa: E402
from masqiller_calibration.rosio import Session  # noqa: E402

SCR = os.path.join(PKG, 'scripts')
GZ_XACRO = os.path.expanduser('~/ros2_ws/src/masqiller_description/urdf/masqiller_gazebo.xacro')


def sh(args, log):
    print('$ ' + ' '.join(args), flush=True)
    r = subprocess.run(['python3'] + args, capture_output=True, text=True)
    log.write('$ ' + ' '.join(args) + '\n' + r.stdout + r.stderr + '\n')
    print(r.stdout[-1500:] + (r.stderr[-1500:] if r.returncode else ''), flush=True)
    return r.returncode


def ang_deg(Ra, Rb):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Ra.T @ Rb) - 1) / 2))))


def noise_means():
    """per unit: gyro mean (3), accel mean (3) from the <imu> blocks in masqiller_gazebo.xacro."""
    s = open(GZ_XACRO).read(); out = {}
    for u in 'abc':
        blk = s[s.index(f'<gazebo reference="imu_{u}_link">'):]
        blk = blk[:blk.index('</gazebo>')]
        m = [float(v) for v in re.findall(r'<mean>([-0-9.e]+)</mean>', blk)]
        out[u] = (np.array(m[0:3]), np.array(m[3:6]))
    return out


def base_height(S):
    """base_link height above the floor at lift 0 (on the robot: tape measure).  Sim: truth footprint z + 0.12."""
    arr, _m = Session(S).load('static_level')
    return float(np.mean(arr['truth_p'][:, 2]) + 0.12)


def solve(S, truth_path, log):
    st = json.load(open(os.path.join(S, 'session_truth.json')))
    bh = base_height(S)
    B = os.path.join(S, 'imu_bench'); C = os.path.join(S, 'camera_jig'); W = os.path.join(S, 'width')
    if os.path.isdir(B):
        sh([f'{SCR}/calib_imu.py', 'bench-solve', '--session', B, '--out', os.path.join(S, 'imu_bench.yaml')], log)
    if os.path.isdir(C):
        for cam, model in (('pin', 'pinhole'), ('fish', 'fisheye')):
            sh([f'{SCR}/calib_camera_intrinsics.py', 'solve', '--session', C, '--name', cam, '--model', model], log)
    bench = os.path.join(S, 'imu_bench.yaml')
    sh([f'{SCR}/calib_imu.py', 'robot-solve', '--session', S, '--out', os.path.join(S, 'imu.yaml')]
       + (['--bench', bench] if os.path.exists(bench) else []), log)
    # tilt first: square-solve uses its lidar height / roll / pitch; chassis attitude at the wall from the calibrated IMUs
    sh([f'{SCR}/calib_lidar.py', 'tilt-solve', '--session', S, '--base-height', f'{bh:.5f}'], log)
    sh([f'{SCR}/calib_lidar.py', 'square-solve', '--session', S, '--gap', f'{st["square_gap"]:.5f}',
        '--base-height', f'{bh:.5f}', '--imu', os.path.join(S, 'imu.yaml')], log)
    sh([f'{SCR}/calib_lidar.py', 'spin-solve', '--session', S], log)
    sh([f'{SCR}/calib_lidar.py', 'solve', '--session', S, '--out', os.path.join(S, 'lidar.yaml')], log)
    r, p, _y = st['camera_base_pose']['rpy']
    for name, joint in (('front', 'camera_link_joint'), ('rear', 'camera_rear_link_joint')):
        t = st[f'{name}_target_in_base']
        sh([f'{SCR}/calib_camera_extrinsics.py', 'solve', '--session', S, '--name', name, '--joint', joint,
            '--target-pose', ' '.join(f'{v:.6f}' for v in t['xyz'] + t['rpy_deg']), '--ground',
            '--incl', f'{math.degrees(r):.4f} {math.degrees(p):.4f}', '--base-height', f'{bh:.5f}'], log)
    lid = ['--lidar', os.path.join(S, 'lidar.yaml')]
    sh([f'{SCR}/calib_wheel_radius.py', 'solve', '--session', S] + lid, log)
    # steer zero after the wheel radius: wheel surface speeds from the solved radius (speed factors ~1)
    wr = os.path.join(S, 'wheel_radius.yaml')
    lid = lid + (['--wheel-radius', wr] if os.path.exists(wr) else [])
    sh([f'{SCR}/calib_steer_zero.py', 'solve', '--session', S, '--out', os.path.join(S, 'steer_zero_toe0.yaml')] + lid, log)
    tr = yaml.safe_load(open(truth_path))['joints']
    toe = sum(math.degrees(tr[f'{n}_steer_joint']['rpy'][2]) * sg for n, sg in zip(NAMES, (1, -1, -1, 1))) / 4
    sh([f'{SCR}/calib_steer_zero.py', 'solve', '--session', S, '--toe-deg', f'{toe:.4f}',
        '--out', os.path.join(S, 'steer_zero.yaml')] + lid, log)
    if os.path.isdir(W):
        sh([f'{SCR}/calib_width.py', 'solve', '--session', W, '--rod-separation-at-zero', '0.60',
            '--out', os.path.join(S, 'width.yaml')], log)
    M = os.path.join(S, 'merged')
    args = [f'{SCR}/calib_merge.py', '--out-dir', M, '--steer-in-driver']
    for k, f in (('imu', 'imu.yaml'), ('lidar', 'lidar.yaml'), ('camera', 'front_extrinsics.yaml'),
                 ('camera-rear', 'rear_extrinsics.yaml'), ('wheel', 'wheel_radius.yaml'), ('width', 'width.yaml'),
                 ('steer', 'steer_zero.yaml')):
        if os.path.exists(os.path.join(S, f)):
            args += [f'--{k}', os.path.join(S, f)]
    sh(args, log)


def row(rows, tool, qty, truth, est, err, tol, unit):
    ok = bool(np.isfinite(err) and abs(err) <= tol)
    rows.append(dict(tool=tool, quantity=qty, truth=truth, estimate=est, error=float(err), tolerance=tol, unit=unit, ok=ok))


def fmt(v):
    if isinstance(v, (list, tuple, np.ndarray)):
        return '[' + ' '.join(f'{x:+.4g}' for x in v) + ']'
    return f'{v:+.5g}' if isinstance(v, float) else str(v)


def validate(S, truth_path):
    T = yaml.safe_load(open(truth_path)); TJ = T['joints']; NJ = joints(); rows = []
    rd = lambda f: results.read(os.path.join(S, f)) if os.path.exists(os.path.join(S, f)) else None  # noqa: E731
    jt = lambda j: (np.array(TJ.get(j, NJ[j])['xyz'], float), np.array(TJ.get(j, NJ[j])['rpy'], float))  # noqa: E731
    means = noise_means(); sc = T['relays']['acc_scale']
    # 1 IMU bench
    b = rd('imu_bench.yaml')
    if b:
        for u in 'abc':
            gm, am = means[u]; s = np.array(sc[u]); e = b['units'][u]
            ab_t = s * am
            row(rows, 'imu bench', f'{u} gyro bias [deg/s]', np.degrees(gm), np.degrees(e['gyro_bias']),
                np.degrees(np.abs(np.array(e['gyro_bias']) - gm).max()), 0.01, 'deg/s max')
            row(rows, 'imu bench', f'{u} acc bias [m/s2]', ab_t, e['acc_bias'], np.abs(np.array(e['acc_bias']) - ab_t).max(), 0.01, 'm/s2 max')
            row(rows, 'imu bench', f'{u} acc scale', s, e['acc_scale'], np.abs(np.array(e['acc_scale']) - s).max(), 0.002, 'max')
    # 1 IMU on the robot
    m = rd('imu.yaml')
    if m:
        for u in 'abc':
            xyz_t, rpy_t = jt(f'imu_{u}_link_joint'); e = m['units'][u]
            row(rows, 'imu body', f'{u} mount rpy [deg]', np.degrees(rpy_t), np.degrees(e['rpy']),
                ang_deg(rpy_to_R(*rpy_t), rpy_to_R(*e['rpy'])), 0.2, 'deg (rotation angle)')
            row(rows, 'imu body', f'{u} gyro bias in-situ [deg/s]', np.degrees(means[u][0]), np.degrees(e['gyro_bias']),
                np.degrees(np.abs(np.array(e['gyro_bias']) - means[u][0]).max()), 0.02, 'deg/s max')
    # 2 intrinsics (gz ideal cameras: pinhole f = (w/2)/tan(hfov/2); equidistant f = (w/2)/(hfov/2); principal point w/2, h/2)
    for cam, f_t in (('pin', 320 / math.tan(1.2043 / 2)), ('fish', 320 / (2.234 / 2))):
        e = rd(os.path.join('camera_jig', f'{cam}_intrinsics.yaml'))
        if e:
            row(rows, 'intrinsics', f'{cam} fx [px]', f_t, e['fx'], (e['fx'] - f_t) / f_t * 100, 0.5, '% of f')
            row(rows, 'intrinsics', f'{cam} fy [px]', f_t, e['fy'], (e['fy'] - f_t) / f_t * 100, 0.5, '% of f')
            row(rows, 'intrinsics', f'{cam} cx,cy [px]', [320, 240], [e['cx'], e['cy']],
                max(abs(e['cx'] - 320), abs(e['cy'] - 240)), 2.0, 'px (vs w/2, h/2; 0.5 px convention)')
            row(rows, 'intrinsics', f'{cam} reprojection rms', 0.0, e['rms_px'], e['rms_px'], 0.5, 'px')
    # 3 camera extrinsics
    for name, joint in (('front', 'camera_link_joint'), ('rear', 'camera_rear_link_joint')):
        e = rd(f'{name}_extrinsics.yaml')
        if not e:
            continue
        xyz_t, rpy_t = jt(joint)
        row(rows, 'camera extr', f'{name} rpy [deg]', np.degrees(rpy_t), np.degrees(e['rpy']),
            ang_deg(rpy_to_R(*rpy_t), rpy_to_R(*e['rpy'])), 0.3, 'deg (rotation angle)')
        row(rows, 'camera extr', f'{name} xyz [m]', xyz_t, e['xyz'], np.linalg.norm(np.array(e['xyz']) - xyz_t) * 1000, 10, 'mm')
        g = e.get('ground')
        if g and 'pitch_vs_chassis_deg' in g:
            # depth frame = colour frame in the sim; floor pitch of the camera = joint pitch (roll 0)
            row(rows, 'camera ground', f'{name} pitch vs chassis (depth) [deg]', math.degrees(rpy_t[1]), g['pitch_vs_chassis_deg'],
                g['pitch_vs_chassis_deg'] - math.degrees(rpy_t[1]), 0.5, 'deg')
            if 'camera_z_in_base_m' in g:
                row(rows, 'camera ground', f'{name} z in base (depth) [m]', xyz_t[2], g['camera_z_in_base_m'],
                    (g['camera_z_in_base_m'] - xyz_t[2]) * 1000, 10, 'mm')
    # 4 lidar
    e = rd('lidar.yaml')
    if e:
        xyz_t, rpy_t = jt('laser_link_joint')
        for k, nm in enumerate(('roll', 'pitch', 'yaw')):
            row(rows, 'lidar', f'{nm} [deg]', math.degrees(rpy_t[k]), math.degrees(e['rpy'][k]),
                math.degrees(e['rpy'][k] - rpy_t[k]), 0.25, f'deg ({e["sources"].get(nm)})')
        row(rows, 'lidar', 'z [m]', xyz_t[2], e['xyz'][2], (e['xyz'][2] - xyz_t[2]) * 1000, 5, 'mm (tilt)')
        row(rows, 'lidar', 'y [m]', xyz_t[1], e['xyz'][1], (e['xyz'][1] - xyz_t[1]) * 1000, 5, 'mm (square)')
        for f, nm in (('lidar_tilt.yaml', 'yaw from tilt only'), ):
            t = rd(f)
            if t:
                row(rows, 'lidar', f'{nm} [deg]', math.degrees(rpy_t[2]), t['yaw_deg'], t['yaw_deg'] - math.degrees(rpy_t[2]), 0.5, 'deg (check)')
    # 5 wheel radius
    e = rd('wheel_radius.yaml')
    if e:
        r_t = T['wheel_radius']
        row(rows, 'wheel radius', 'mean radius [m]', r_t, e['wheel_radius'], (e['wheel_radius'] - r_t) * 1000, 0.3, 'mm')
    # 6 width belt
    e = rd('width.yaml')
    if e:
        wb = T['relays']['width_belt']
        row(rows, 'width belt', 'scale', wb['scale'], e['scale'], e['scale'] - wb['scale'], 0.01, '')
        row(rows, 'width belt', 'offset [m]', wb['offset'], e['offset'], (e['offset'] - wb['offset']) * 1000, 1.0, 'mm')
        row(rows, 'width belt', 'backlash [m]', wb['backlash'], e['backlash'], (e['backlash'] - wb['backlash']) * 1000, 1.0, 'mm')
    # 7 steering
    off_t = np.array([math.degrees(TJ[f'{n}_steer_joint']['rpy'][2]) for n in NAMES])
    modes_t = dict(common=off_t.mean(), front_rear=(off_t @ [1, 1, -1, -1]) / 4, left_right=(off_t @ [1, -1, 1, -1]) / 4,
                   toe=(off_t @ [1, -1, -1, 1]) / 4)
    e0 = rd('steer_zero_toe0.yaml')
    if e0:
        for k in ('common', 'front_rear', 'left_right'):
            row(rows, 'steer zero', f'mode {k} [deg]', modes_t[k], e0['modes_deg'][k], e0['modes_deg'][k] - modes_t[k], 0.3, 'deg (from driving)')
    e = rd('steer_zero.yaml')
    if e:
        for n, t in zip(NAMES, off_t):
            row(rows, 'steer zero', f'{n} offset [deg]', t, e['offsets_deg'][n], e['offsets_deg'][n] - t, 0.3, 'deg (toe from jig)')
    print(f'\n{"tool":13s} {"quantity":36s} {"truth":>30s} {"estimate":>30s} {"error":>9s} {"tol":>6s}  unit')
    for r in rows:
        print(f'{r["tool"]:13s} {r["quantity"]:36s} {fmt(r["truth"]):>30s} {fmt(r["estimate"]):>30s} {r["error"]:+9.4f} {r["tolerance"]:6g}  '
              f'{r["unit"]}  {"ok" if r["ok"] else "FAIL"}')
    nf = sum(not r['ok'] for r in rows)
    print(f'\n{len(rows) - nf}/{len(rows)} within tolerance')
    results.write(os.path.join(S, 'validation.yaml'), dict(rows=rows, passed=len(rows) - nf, total=len(rows)),
                  'solve_and_validate.py: sim truth vs calibration estimate')
    return nf


def main():
    S = os.path.abspath(sys.argv[1])
    tp = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else os.path.join(HERE, 'truth_width.yaml')
    if '--no-solve' not in sys.argv:
        with open(os.path.join(S, 'solve.log'), 'w') as log:
            solve(S, tp, log)
    sys.exit(1 if validate(S, tp) else 0)


if __name__ == '__main__':
    main()
