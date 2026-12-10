#!/usr/bin/env python3
"""Set a model pose through the gz UserCommands service (sim only).
  gz_set_pose.py <world> <model> x y z roll pitch yaw
  gz_set_pose.py <world> imu_jig --face +x|-x|+y|-y|+z|-z [x y]     (cube with that plate axis up, at x y)"""
import math
import sys

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.pose_pb2 import Pose
from gz.transport import Node

FACES = {'+z': (0, 0, 0), '-z': (math.pi, 0, 0), '+x': (0, -math.pi / 2, 0), '-x': (0, math.pi / 2, 0),
         '+y': (math.pi / 2, 0, 0), '-y': (-math.pi / 2, 0, 0)}


def quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def set_pose(world, model, xyz, rpy):
    req = Pose(); req.name = model
    req.position.x, req.position.y, req.position.z = xyz
    q = quat(*rpy); req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = q
    ok, rep = Node().request(f'/world/{world}/set_pose', req, Pose, Boolean, 5000)
    return ok and rep.data


def main():
    world, model = sys.argv[1:3]
    if sys.argv[3] == '--face':
        xy = [float(v) for v in sys.argv[5:7]] if len(sys.argv) > 6 else [0.0, 0.0]
        ok = set_pose(world, model, (xy[0], xy[1], 0.0615), FACES[sys.argv[4]])
    else:
        x, y, z, r, p, yw = map(float, sys.argv[3:9]); ok = set_pose(world, model, (x, y, z), (r, p, yw))
    print('set_pose', 'ok' if ok else 'FAILED'); sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
