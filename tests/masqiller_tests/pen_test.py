"""Rubicon wheel penetration: settle, then drive / crab / spin; after each stop measure each wheel's penetration into
the heightmap collision surface (see wheel_contact.py). REPORT with per-stop values and the max."""
import json, os, re, subprocess, sys, time
import numpy as np
sys.argv = [sys.argv[0], os.path.expanduser('~/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/models/roboterrain/rubicon/materials/textures/Heightmap.png')]
src = open(os.path.expanduser('~/swerve_metrics/masqiller_tests/wheel_contact.py')).read().split('rclpy.init()')[0]
exec(src)
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
rclpy.init(); n = Node('pen_test', parameter_overrides=[Parameter('use_sim_time', value=True)]); buf = Buffer(); TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
def hold(s, vx=0.0, vy=0.0, wz=0.0):
    t = Twist(); t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz); t0 = now()
    while now() - t0 < s: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
def measure():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True).stdout
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    P, Rb = np.array(rows[-2]), rpy_rot(*rows[-1]); res = []
    for w in ['front_left', 'front_right', 'rear_left', 'rear_right']:
        tf = buf.lookup_transform('base_footprint', f'{w}_wheel', rclpy.time.Time()).transform
        c = P + Rb @ np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        ax = Rb @ quat_rot([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]) @ np.array([0, 1, 0]); best = 9
        for dx in np.linspace(-0.06, 0.06, 41):
            for dy in np.linspace(-0.06, 0.06, 41):
                p = np.array([c[0] + dx, c[1] + dy, 0.0]); p[2] = h(p[0], p[1]); v = p - c
                if abs(v @ ax) <= HW: best = min(best, np.linalg.norm(v - (v @ ax) * ax))
        res.append(round(max(0.0, R - best) * 1e3, 1))
    return res
rep = {'case': os.environ.get('CASE'), 'stops': []}
for name, mv in [('rest', (0, 0, 0)), ('fwd', (0.2, 0, 0)), ('crab', (0, 0.2, 0)), ('spin', (0, 0, 0.6)), ('back', (-0.2, 0, 0))]:
    hold(5.0, *mv); hold(2.5); rep['stops'].append({'after': name, 'pen_mm': measure()})
allv = [v for s in rep['stops'] for v in s['pen_mm']]
rep['max_mm'] = max(allv); rep['mean_mm'] = round(sum(allv) / len(allv), 1)
print('REPORT ' + json.dumps(rep))
