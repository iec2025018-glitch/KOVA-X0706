"""Wheel-vs-heightmap penetration on Rubicon (8-bit Heightmap.png, 37.5 x 37.5 x 5 m): for each wheel, the minimum
radial distance from the wheel axis to the collision surface inside the tyre width, vs the 0.040 m radius."""
import math, re, subprocess, sys, time
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
H = sys.argv[1]; R, HW = 0.040, 0.015
A = np.asarray(Image.open(H)).astype(float) / 255.0 * 5.0; N = A.shape[0]; S = 37.5
def h(x, y):
    c = (x + S / 2) / S * (N - 1); r = (S / 2 - y) / S * (N - 1)
    c0, r0 = int(c), int(r); fc, fr = c - c0, r - r0
    return A[r0, c0] * (1 - fc) * (1 - fr) + A[r0, c0 + 1] * fc * (1 - fr) + A[r0 + 1, c0] * (1 - fc) * fr + A[r0 + 1, c0 + 1] * fc * fr
def quat_rot(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def rpy_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
rclpy.init(); n = Node('wheel_contact'); buf = Buffer(); TransformListener(buf, n)
t0 = time.time()
while time.time() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.1)
out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True).stdout
rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
P, Rb = np.array(rows[-2]), rpy_rot(*rows[-1])
for w in ['front_left', 'front_right', 'rear_left', 'rear_right']:
    tf = buf.lookup_transform('base_footprint', f'{w}_wheel', rclpy.time.Time()).transform
    c = P + Rb @ np.array([tf.translation.x, tf.translation.y, tf.translation.z])
    ax = Rb @ quat_rot([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]) @ np.array([0, 1, 0])  # wheel axle = link y?
    best = 9
    for dx in np.linspace(-0.06, 0.06, 49):
        for dy in np.linspace(-0.06, 0.06, 49):
            p = np.array([c[0] + dx, c[1] + dy, 0.0]); p[2] = h(p[0], p[1]); v = p - c
            if abs(v @ ax) <= HW:
                best = min(best, np.linalg.norm(v - (v @ ax) * ax))
    print(f'{w:12s} centre z {c[2]:.4f}  ground under centre {h(c[0], c[1]):.4f}  min radial dist {best*1e3:6.1f} mm  -> penetration {max(0, R - best)*1e3:5.1f} mm  axle {np.round(ax, 2)}')
