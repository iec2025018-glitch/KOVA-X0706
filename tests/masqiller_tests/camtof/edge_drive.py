"""Platform 2 m wide, 0.3 m above the floor. The rover must not drive off it sideways."""
from common import *
st = dict(drops=[], events=0)
def on(m):
    st['drops'] = json.loads(m.data)['drops']
    st['events'] += 1
n.create_subscription(String, '/side_drop', on, 10)
spin(4)
HALF, WHEEL = 1.0, 0.299      # platform half width; outer wheel face from the rover centre line
def report(tag):
    x, y, z = pose()[:3]
    margin = HALF - (abs(y) + WHEEL)
    print(f'RESULT {tag}: x {x:.2f} y {y:.2f} z {z:.3f} drops {st["drops"]} wheel-to-edge margin {margin*100:.1f} cm', flush=True)
    return x, y, z
report('start')
spin(6, 0.3, 0.0); report('straight along the middle (no drop events expected, got %d)' % st['events'])
spin(12, 0.0, 0.15); report('crab LEFT 0.15 m/s')
x0 = pose()[0]; spin(5, 0.2, 0.0); x1 = report('drive along the left edge')[0]; print(f'RESULT moved {x1 - x0:.2f} m along the edge')
y0 = pose()[1]; spin(3, 0.0, -0.15); print(f'RESULT crab away: {pose()[1] - y0:+.2f} m')
spin(25, 0.0, -0.3); report('crab RIGHT 0.30 m/s (full side speed)')
spin(5, 0.0, 0.2); report('back to the middle')
spin(1)
y = pose()[1]
spin(15, 0.15, 0.1); report('diagonal towards the left edge (vx 0.15, vy 0.1)')
q = []
n.create_subscription(Float64, '/track_width_offset_drop', lambda m: q.append(m.data), 10)
for _ in range(15):
    pub_w.publish(Float64(data=0.1)); spin(0.3)
print(f'RESULT widen request 0.1 over a drop -> passed on {q[-1] if q else None}')
