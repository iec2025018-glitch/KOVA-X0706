"""Result files.

Each tool writes <out_dir>/<tool>.yaml with its estimate (+ uncertainty, + the nominal value). calib_merge.py combines
them into the files the robot consumes:
  masqiller_calibration.yaml  -> URDF overrides: xacro masqiller.urdf.xacro calibration:=<file> (or env MASQILLER_CALIBRATION)
                                 joints: {<joint>: {xyz, rpy}}, wheel_radius (sim contact radius = measured effective radius)
  calibration_params.yaml     -> ROS parameters: imu_fusion (gyro_bias, acc_bias, acc_scale, mount_rpy, lever_arms),
                                 imu_complementary (acc_bias of the attitude IMU, calib_imu_level.py),
                                 swerve_driver / swerve_odometry (wheel_radius, wheel_radii)
  hardware_calibrated.yaml    -> copy of masqiller_bringup/config/hardware.yaml with wheel scale, per-joint steer
                                 offsets and width-belt scale / offset replaced
"""
import datetime
import os

import numpy as np
import yaml


def _clean(o):
    if isinstance(o, dict):
        return {str(k): _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return _clean(o.tolist())
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, float):
        return float(round(o, 9))
    return o


def write(path, data, header=''):
    path = os.path.abspath(os.path.expanduser(path)); os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(f'# masqiller_calibration result, {datetime.datetime.now().isoformat(timespec="seconds")}\n')
        for line in header.strip().splitlines():
            f.write('# ' + line + '\n')
        yaml.safe_dump(_clean(data), f, sort_keys=False, default_flow_style=None, width=140)
    return path


def read(path):
    with open(os.path.expanduser(path)) as f:
        return yaml.safe_load(f)
