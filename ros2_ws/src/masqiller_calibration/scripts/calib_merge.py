#!/usr/bin/env python3
"""Merge the per-tool results into the files the robot consumes.  docs/CALIBRATION.md section 8.

  calib_merge.py --out-dir D [--imu imu.yaml] [--lidar lidar.yaml] [--camera front_extrinsics.yaml]
                 [--camera-rear rear_extrinsics.yaml] [--wheel wheel_radius.yaml] [--width width.yaml]
                 [--steer steer_zero.yaml] [--imu-level imu_level.yaml]
                 [--hardware masqiller_bringup/config/hardware.yaml] [--counts-per-rev 827]
writes
  D/masqiller_calibration.yaml  URDF overrides: xacro ... calibration:=D/masqiller_calibration.yaml
                                (or export MASQILLER_CALIBRATION=<file> before any launch: sim spawn and real bringup)
  D/calibration_params.yaml     ROS params for imu_fusion, imu_complementary, swerve_driver, swerve_odometry
                                (bringup.launch.py calibration_params:=... for swerve_driver/odometry and, with
                                imu_filter:=true, imu_complementary; imu_fusion: --ros-args --params-file ...;
                                export MASQILLER_CALIBRATION_PARAMS=<file>: imu_complementary started any other way)
  D/hardware_calibrated.yaml    hardware.yaml with the wheel encoder scale, steer offsets and width-belt scale/offset
                                (bringup.launch.py hardware_params:=...)
"""
import argparse
import math
import os
import sys

import yaml

from masqiller_calibration import results
from masqiller_calibration.nominal import NAMES, WHEEL_COUNTS_PER_REV


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out-dir', required=True)
    for k in ('imu', 'lidar', 'camera', 'camera-rear', 'wheel', 'width', 'steer'):
        ap.add_argument('--' + k, default='')
    ap.add_argument('--imu-level', default='',
                    help='imu_level.yaml from calib_imu_level.py -> imu_complementary acc_bias (attitude IMU offset)')
    ap.add_argument('--imu-level-any-frame', action='store_true',
                    help='accept an imu-level result whose frame is not imu_link (the frame imu_complementary reads)')
    ap.add_argument('--hardware', default=os.path.expanduser('~/ros2_ws/src/masqiller_bringup/config/hardware.yaml'))
    ap.add_argument('--counts-per-rev', type=float, default=WHEEL_COUNTS_PER_REV)
    ap.add_argument('--steer-in-driver', action='store_true',
                    help='put the steering offsets into swerve_driver/odometry steer_offsets (sim) instead of hardware.yaml')
    a = ap.parse_args()
    R = {k: results.read(getattr(a, k.replace('-', '_'))) for k in ('imu', 'lidar', 'camera', 'camera-rear', 'wheel', 'width', 'steer')
         if getattr(a, k.replace('-', '_'))}
    joints = {}; params = {}; summary = []
    if 'imu' in R:
        u = R['imu']['units']
        for k in 'abc':
            joints[f'imu_{k}_link_joint'] = dict(xyz=u[k]['xyz'], rpy=u[k]['rpy'])
        fp = dict(mount_rpy=sum((list(u[k]['rpy']) for k in 'abc'), []),
                  lever_arms=sum((list(u[k]['lever_arm']) for k in 'abc'), []),
                  gyro_bias=sum((list(u[k]['gyro_bias']) for k in 'abc'), []))
        if 'acc_bias' in u['a']:
            fp['acc_bias'] = sum((list(u[k]['acc_bias']) for k in 'abc'), [])
            fp['acc_scale'] = sum((list(u[k]['acc_scale']) for k in 'abc'), [])
        params['imu_fusion'] = {'ros__parameters': fp}
        summary.append('imu: mount rpy, lever arms, gyro bias' + (', accel bias/scale' if 'acc_bias' in fp else ''))
    if a.imu_level:
        # attitude IMU (/imu/data or /imu/data_raw, imu_link) offset -> imu_complementary.py acc_bias (the filter
        # subtracts it before the gravity tilt); the node name is imu_complementary (swerve_sim_env script)
        lv = results.read(a.imu_level)
        ab = [float(v) for v in lv.get('acc_bias', [])]
        if lv.get('tool') != 'imu_level' or len(ab) != 3 or not all(math.isfinite(v) for v in ab):
            sys.exit(f'calib_merge: {a.imu_level} is not a calib_imu_level.py result with a 3-element acc_bias')
        frame = lv.get('frame') or ''
        if frame not in ('', 'imu_link') and not a.imu_level_any_frame:
            sys.exit(f'calib_merge: {a.imu_level} was measured in frame {frame!r}, imu_complementary reads imu_link '
                     '(--imu-level-any-frame to accept)')
        params['imu_complementary'] = {'ros__parameters': {'acc_bias': ab}}
        summary.append(f'imu level: imu_complementary acc_bias [{ab[0]:+.4f} {ab[1]:+.4f} {ab[2]:+.4f}] m/s2 '
                       f'(topic {lv.get("topic", "?")}, tilt accuracy ~{float(lv.get("tilt_accuracy_deg", math.nan)):.2f} deg)')
    for key in ('lidar', 'camera', 'camera-rear'):
        if key in R:
            joints[R[key]['joint']] = dict(xyz=R[key]['xyz'], rpy=R[key]['rpy']); summary.append(f'{key}: {R[key]["joint"]}')
    urdf = dict(joints=joints)
    drv = {}
    if 'wheel' in R:
        w = R['wheel']
        urdf['wheel_radius'] = w['wheel_radius']
        drv['wheel_radius'] = w['wheel_radius']
        if w.get('per_wheel_valid'):
            drv['wheel_radii'] = [w['wheel_radii'][n] for n in NAMES]
        summary.append(f'wheel radius {w["wheel_radius"] * 1000:.2f} mm')
    if 'steer' in R and a.steer_in_driver:
        drv['steer_offsets'] = [R['steer']['offsets'][n] for n in NAMES]
    if drv:
        params['swerve_driver'] = {'ros__parameters': dict(drv)}
        params['swerve_odometry'] = {'ros__parameters': dict(drv)}
    os.makedirs(a.out_dir, exist_ok=True)
    p1 = results.write(os.path.join(a.out_dir, 'masqiller_calibration.yaml'), urdf,
                       'URDF overrides for masqiller.urdf.xacro (arg calibration:=<this file> or env MASQILLER_CALIBRATION)')
    p2 = results.write(os.path.join(a.out_dir, 'calibration_params.yaml'), params,
                       'ROS parameters: imu_fusion / imu_complementary / swerve_driver / swerve_odometry '
                       '(load after masqiller_shared.yaml)')
    # hardware.yaml copy
    hw = yaml.safe_load(open(a.hardware))
    J = hw['joints']
    J['wheel']['scale'] = a.counts_per_rev / (2 * math.pi)
    if 'steer' in R and not a.steer_in_driver:
        J['steer']['offsets'] = [float(R['steer']['offsets'][n]) for n in NAMES]
        summary.append('steer offsets -> hardware.yaml steer.offsets')
    if 'width' in R:
        wb = R['width']
        scale_old = float(J['width']['scale']); off_old = float(J['width'].get('offset', 0.0))
        J['width']['scale'] = scale_old / wb['scale']
        if math.isfinite(wb['offset']):
            J['width']['offset'] = wb['scale'] * off_old + wb['offset']
        J['width']['backlash_measured'] = wb['backlash']
        summary.append(f'width belt scale x{wb["scale"]:.4f}, backlash {wb["backlash"] * 1000:.1f} mm')
    p3 = os.path.join(a.out_dir, 'hardware_calibrated.yaml')
    with open(p3, 'w') as f:
        f.write('# masqiller_bringup hardware.yaml with calibrated values (calib_merge.py): wheel scale = counts per rev / 2 pi,\n'
                '# steer.offsets (per joint, rad), width scale / offset from the belt calibration. Comments of the original are lost.\n')
        yaml.safe_dump(hw, f, sort_keys=False, default_flow_style=None, width=140)
    print('\n'.join(summary)); print('wrote', p1, p2, p3, sep='\n  ')


if __name__ == '__main__':
    main()
