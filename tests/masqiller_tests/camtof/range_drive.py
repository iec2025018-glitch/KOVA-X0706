"""What each camera detects with the rover standing still and one object straight ahead at a set distance."""
import sys
from common import *
W = 'masqiller_test'
got = {'low': [], 'level': []}


def on_obj(m):
    d = json.loads(m.data)
    got.setdefault(d.get('camera'), []).append(d['objects'])


n.create_subscription(String, '/perception/objects', on_obj, 10)
t = time.time()
while not (got['low'] or got['level']) and time.time() - t < 300:
    rclpy.spin_once(n, timeout_sec=0.2)
if not (got['low'] or got['level']):
    sys.exit('RESULT no detector output')
spin(3)
p = pose()
for name, z, roll, yaw in [('person', 0.0, 0.0, -1.5708), ('chair', 0.0, 0.0, 0.0), ('pipe', 0.08, 1.5708, 0.0)]:
    for dist in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0):
        set_pose(W, name, p[0] + dist, p[1], z, roll, yaw)
        spin(2)
        for v in got.values():
            v.clear()
        spin(4)
        out = []
        for cam in ('low', 'level'):
            fr = got[cam]
            hit = [o for objs in fr for o in objs if o.get('score', 0) > 0]
            seen = sum(1 for objs in fr if objs)
            names = sorted({o['name'] for o in hit})
            xs = [o['x'] for o in hit if o.get('x') is not None]
            out.append(f"{cam} {seen}/{len(fr)} {','.join(names) or '-'}" + (f' x={sum(xs)/len(xs):.2f}' if xs else ''))
        print(f'RESULT {name} at {dist} m: ' + ' | '.join(out), flush=True)
    set_pose(W, name, 5.0, 15.0 + len(name), z, roll, yaw)
    spin(2)
