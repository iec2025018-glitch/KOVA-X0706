#!/usr/bin/env python3
"""Place the checkerboard of calib_camera_jig.sdf for capture i (deterministic pose list per camera).
  jig_board.py pin|fish <i>"""
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..'))
from make_worlds import CAM_FISH, CAM_PIN, NX, NY, SQ, board_pose_facing  # noqa: E402
from masqiller_calibration.geom import R_to_rpy, rpy_to_R  # noqa: E402

CAMS = {'pin': (np.array(CAM_PIN), (0.55, 1.3), 24, 17), 'fish': (np.array(CAM_FISH), (0.35, 0.8), 52, 38)}


def pose(cam, i):
    c, (d0, d1), az_max, el_max = CAMS[cam]
    rng = np.random.default_rng(1000 + i)
    d = rng.uniform(d0, d1); az = math.radians(rng.uniform(-az_max, az_max)); el = math.radians(rng.uniform(-el_max, el_max))
    centre = c + d * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    o, rpy = board_pose_facing(centre, c)
    R = rpy_to_R(rpy)
    tilt = rpy_to_R(math.radians(rng.uniform(-30, 30)), math.radians(rng.uniform(-30, 30)), math.radians(rng.uniform(-20, 20)))
    Rn = R @ tilt
    mid = np.array([(NX - 1) * SQ / 2, (NY - 1) * SQ / 2, 0.0])
    o = centre - Rn @ mid
    return o, R_to_rpy(Rn)


if __name__ == '__main__':
    o, r = pose(sys.argv[1], int(sys.argv[2]))
    subprocess.run(['python3', os.path.join(HERE, 'gz_set_pose.py'), 'calib_room', 'board'] + [f'{v:.6f}' for v in list(o) + list(r)], check=False)
