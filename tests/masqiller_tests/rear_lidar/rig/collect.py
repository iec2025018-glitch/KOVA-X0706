#!/usr/bin/env python3
"""collect.py OUT.npz topic... : first PointCloudPacked per gz topic (after 8 s) -> npz of (N,3) sensor-frame xyz."""
import sys, time, numpy as np
from gz.msgs.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport import Node
got = {}; t0 = time.time()
def cb(topic):
    def f(m):
        if topic in got or time.time() - t0 < 8:
            return
        off = {fl.name: fl.offset for fl in m.field}
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
        got[topic] = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], -1)
    return f
n = Node()
for t in sys.argv[2:]:
    n.subscribe(PointCloudPacked, t, cb(t))
while len(got) < len(sys.argv) - 2 and time.time() - t0 < 240:
    time.sleep(0.5)
np.savez(sys.argv[1], **{k.strip('/').replace('/', '_'): v for k, v in got.items()})
print('saved', {k: v.shape for k, v in got.items()})
