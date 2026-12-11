"""Yosemite wheel penetration + RTF + server memory. Ground reference = the collision meshes (yos_ground.py, SITE env).
Settle, measure RTF at rest (20 s wall), then drive fwd / crab / spin / back (RTF per move) and after each stop measure
each wheel's penetration: min radial distance from the wheel axle to the mesh surface inside the tyre width vs R=0.040."""
import json, math, os, re, subprocess, sys, time
import numpy as np
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests'))
from yos_ground import Ground
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
R, HW = 0.040, 0.015
G = Ground(os.environ['SITE'])
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def rpy_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
def mem_mb():
    pg = int(os.environ['WPID']); rss = hwm = 0
    for d in os.listdir('/proc'):
        if not d.isdigit(): continue
        try:
            st = open(f'/proc/{d}/stat').read().rsplit(')', 1)[1].split()
            if int(st[2]) != pg: continue
            for l in open(f'/proc/{d}/status'):
                if l.startswith('VmRSS'): rss += int(l.split()[1])
                if l.startswith('VmHWM'): hwm += int(l.split()[1])
        except Exception: pass
    return round(rss / 1024), round(hwm / 1024)
rclpy.init(); n = Node('yos_pen_test', parameter_overrides=[Parameter('use_sim_time', value=True)]); buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
def hold(s, vx=0.0, vy=0.0, wz=0.0):
    t = Twist(); t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz); t0 = now(); w0 = time.time()
    while now() - t0 < s: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
    return (now() - t0) / (time.time() - w0)
def rtf_wall(wall):
    t = Twist(); w0, s0 = time.time(), now()
    while time.time() - w0 < wall: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
    return (now() - s0) / (time.time() - w0)
def measure():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True).stdout
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    P, Rb = np.array(rows[-2]), rpy_rot(*rows[-1]); res, gap, srcs = [], [], []
    for w in ['front_left', 'front_right', 'rear_left', 'rear_right']:
        tf = buf.lookup_transform('base_footprint', f'{w}_wheel', rclpy.time.Time()).transform
        c = P + Rb @ np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        ax = Rb @ quat_rot([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]) @ np.array([0, 1, 0]); best = 9
        for dx in np.linspace(-0.06, 0.06, 41):
            for dy in np.linspace(-0.06, 0.06, 41):
                p = np.array([c[0] + dx, c[1] + dy, 0.0]); p[2] = G.h(p[0], p[1]); v = p - c
                if abs(v @ ax) <= HW: best = min(best, np.linalg.norm(v - (v @ ax) * ax))
        res.append(round(max(0.0, R - best) * 1e3, 1)); gap.append(round((best - R) * 1e3, 1)); srcs.append(G.query(c[0], c[1])[1])
    return res, gap, srcs, [round(v, 3) for v in P]
rep = {'case': os.environ.get('CASE'), 'site': os.environ['SITE'], 'stops': []}
hold(3.0); rep['rtf_rest'] = round(rtf_wall(20.0), 3); rep['mem_rest_mb'] = mem_mb()
drv = []
for name, mv in [('rest', (0, 0, 0)), ('fwd', (0.2, 0, 0)), ('crab', (0, 0.2, 0)), ('spin', (0, 0, 0.6)), ('back', (-0.2, 0, 0))]:
    r = hold(5.0, *mv)
    if name != 'rest': drv.append(r)
    hold(2.5); pen, gap, srcs, pos = measure()
    rep['stops'].append({'after': name, 'pen_mm': pen, 'gap_mm': gap, 'pos': pos, 'surf': srcs, 'rtf': round(r, 3)})
rep['rtf_drive'] = round(sum(drv) / len(drv), 3); rep['mem_end_mb'] = mem_mb()
allv = [v for s in rep['stops'] for v in s['pen_mm']]
rep['max_mm'] = max(allv); rep['mean_mm'] = round(sum(allv) / len(allv), 1)
print('REPORT ' + json.dumps(rep), flush=True)
sys.stdout.flush(); sys.stderr.flush()
os._exit(0)   # 11 Dec: no interpreter teardown (gz.transport + rclpy exit segfault, rc 139, after the data was complete)
