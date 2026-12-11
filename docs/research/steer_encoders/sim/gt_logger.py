"""Gazebo ground truth logger (gz-transport, no ROS bridge: the ROS Pose_V->TFMessage bridge drops the names).
Writes [t_sim, 'gt', {name: [x, y, z, qx, qy, qz, qw]}, ''] lines for the model 'masqiller' (world pose) and its wheel
links (pose relative to the model) to argv[1] until killed. Env: GZ_PARTITION (must start with 'slip')."""
import json
import os
import signal
import sys
import time

from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node

assert os.environ.get('GZ_PARTITION', '').startswith('enc_')
out = open(sys.argv[1], 'w')   # 11 Dec: 'a' mixed re-runs into one file
KEEP = ('masqiller', 'front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel')
run = [True]


def cb(m):
    d = {p.name: [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z,
                  p.orientation.w] for p in m.pose if p.name in KEEP}
    if d:
        out.write(json.dumps([round(m.header.stamp.sec + m.header.stamp.nsec * 1e-9, 4), 'gt', d, '']) + '\n')


signal.signal(signal.SIGINT, lambda *a: run.__setitem__(0, False))
signal.signal(signal.SIGTERM, lambda *a: run.__setitem__(0, False))
n = Node()
n.subscribe(Pose_V, f"/world/{os.environ.get('WORLD', 'validation_courses')}/dynamic_pose/info", cb)
while run[0]:
    time.sleep(0.5)
    out.flush()
out.flush()
os._exit(0)
