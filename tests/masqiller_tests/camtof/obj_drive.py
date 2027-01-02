"""Stop distance for a person, a chair and a pipe straight ahead, driving at 0.3 m/s from 3.5 m."""
import os, sys
from common import *
W = 'masqiller_test'
st = dict(obj=None)
n.create_subscription(String, '/perception/objects', lambda m: st.__setitem__('obj', json.loads(m.data)), 10)
t = time.time()
while st['obj'] is None and time.time() - t < 300:
    rclpy.spin_once(n, timeout_sec=0.2)
if st['obj'] is None:
    sys.exit('RESULT no detector output')
spin(3)
cases = [('person', 0.0, 0.0, -1.5708), ('chair', 0.0, 0.0, 0.0), ('pipe', 0.08, 1.5708, 0.0)]
for name, z, roll, yaw in cases:
    p = pose()
    ox = p[0] + 3.5
    set_pose(W, name, ox, p[1], z, roll, yaw)
    spin(4)
    first, log = [None], []
    def each():
        o = st['obj']
        if first[0] is None and o and o['speed_limit'] == 0.0:
            first[0] = (pose()[0], o.get('camera'), o['reason'])
    last = p[0]
    for _ in range(8):
        spin(2.5, 0.3, each=each)
        x = pose()[0]
        log.append(round(ox - x, 2))
        if x > ox - 0.25 or abs(x - last) < 0.02:
            break
        last = x
    gap = ox - pose()[0]
    stopped = first[0] is not None
    print(f'RESULT {name}: {"stopped" if stopped and gap > 0.3 else "NOT stopped in time"}; final gap base->object centre '
          f'{gap:.2f} m; first stop decision at gap {ox - first[0][0] if stopped else float("nan"):.2f} m '
          f'camera={first[0][1] if stopped else None} reason={first[0][2] if stopped else None}; gaps {log}', flush=True)
    set_pose(W, name, 5.0, 15.0 + len(name), z, roll, yaw)
    spin(1)
    spin(5, -0.2)
    spin(3)
