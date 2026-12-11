"""Gazebo ground-truth logger (gz-transport): [t_sim, 'gt', {masqiller: [x,y,z,qx,qy,qz,qw]}] lines to argv[1].
Copied from masqiller_tests/slip/gt_logger.py (partition check: timing_*)."""
import json
import os
import signal
import sys
import time

from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node

assert os.environ.get('GZ_PARTITION', '').startswith('timing_')
out = open(sys.argv[1], 'w')   # 'w': 'a' mixed the invalidated pre-05:15 run into off_gt.jsonl (2026-12-11)
run = [True]


def cb(m):
    d = {p.name: [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z,
                  p.orientation.w] for p in m.pose if p.name == 'masqiller'}
    if d:
        out.write(json.dumps([round(m.header.stamp.sec + m.header.stamp.nsec * 1e-9, 4), 'gt', d]) + '\n')


signal.signal(signal.SIGINT, lambda *a: run.__setitem__(0, False))
signal.signal(signal.SIGTERM, lambda *a: run.__setitem__(0, False))
n = Node()
n.subscribe(Pose_V, '/world/timing_arena/dynamic_pose/info', cb)
while run[0]:
    time.sleep(0.5)
    out.flush()
out.flush()
os._exit(0)
