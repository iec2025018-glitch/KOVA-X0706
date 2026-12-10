#!/usr/bin/env python3
"""Check that wheel_contact.py's heightmap lookup matches the PHYSICS surface on Rubicon.

Spawns one model whose base is welded to the world, with N vertical prismatic "plumb bobs" (10 mm spheres)
on a grid. Each bob falls straight down and rests on the collision surface; rest height - radius = surface
height at that x,y. Compares with the bilinear lookup (row 0 = +y, as in wheel_contact.py) and with the
y-flipped and nearest-cell variants. Needs a running headless Rubicon world (GZ_PARTITION set).
Usage: hm_probe.py <Heightmap.png> [cx cy half step]
"""
import math, re, subprocess, sys, time
import numpy as np
from PIL import Image

H = sys.argv[1]
cx, cy, half, step = (float(v) for v in (sys.argv[2:6] if len(sys.argv) >= 6 else (-6.5, -2.5, 1.0, 0.25)))
A = np.asarray(Image.open(H)).astype(float) / 255.0 * 5.0; N = A.shape[0]; S = 37.5
RB = 0.01


def bil(x, y, flip=False):
    c = (x + S / 2) / S * (N - 1)
    r = ((y + S / 2) if flip else (S / 2 - y)) / S * (N - 1)
    c0, r0 = int(c), int(r); fc, fr = c - c0, r - r0
    return A[r0, c0] * (1 - fc) * (1 - fr) + A[r0, c0 + 1] * fc * (1 - fr) + A[r0 + 1, c0] * (1 - fc) * fr + A[r0 + 1, c0 + 1] * fc * fr


def tri(x, y):
    """Two triangles per cell (split along the diagonal), the usual heightfield triangulation."""
    c = (x + S / 2) / S * (N - 1); r = (S / 2 - y) / S * (N - 1)
    c0, r0 = int(c), int(r); fc, fr = c - c0, r - r0
    h00, h10, h01, h11 = A[r0, c0], A[r0, c0 + 1], A[r0 + 1, c0], A[r0 + 1, c0 + 1]
    if fc + fr <= 1:
        return h00 + (h10 - h00) * fc + (h01 - h00) * fr
    return h11 + (h01 - h11) * (1 - fc) + (h10 - h11) * (1 - fr)


pts = [(cx + i * step, cy + j * step) for i in np.arange(-half / step, half / step + 1e-9)
       for j in np.arange(-half / step, half / step + 1e-9)]
top = 7.5
links, joints = [], []
for k, (x, y) in enumerate(pts):
    links.append(f'''<link name="b{k}"><pose relative_to="__model__">{x - cx} {y - cy} 0 0 0 0</pose>
      <inertial><mass>0.05</mass><inertia><ixx>2e-6</ixx><iyy>2e-6</iyy><izz>2e-6</izz></inertia></inertial>
      <collision name="c"><geometry><sphere><radius>{RB}</radius></sphere></geometry></collision></link>''')
    joints.append(f'''<joint name="j{k}" type="prismatic"><parent>base</parent><child>b{k}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-10</lower><upper>0</upper></limit><dynamics><damping>0.5</damping></dynamics></axis></joint>''')
sdf = f'''<sdf version="1.9"><model name="probes"><pose>{cx} {cy} {top} 0 0 0</pose>
  <link name="base"><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link>
  <joint name="weld" type="fixed"><parent>world</parent><child>base</child></joint>
  {''.join(links)}{''.join(joints)}</model></sdf>'''
world = sys.argv[6] if len(sys.argv) > 6 else 'challenge'
open('/tmp/claude-1000/s/866732605056/scratchpad/probes.sdf', 'w').write(sdf)
r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '10000', '--req',
                    'sdf_filename: "/tmp/claude-1000/s/866732605056/scratchpad/probes.sdf"'],
                   capture_output=True, text=True)
print('spawn:', r.stdout.strip(), r.stderr.strip()[:200], flush=True)
time.sleep(25)                      # let the bobs fall (wall time; the world runs near real time)
res = []
for k, (x, y) in enumerate(pts):
    out = subprocess.run(['gz', 'model', '-m', 'probes', '-l', f'b{k}'], capture_output=True, text=True).stdout
    ls = out.splitlines()
    idx = [i for i, l in enumerate(ls) if l.strip().startswith('- Pose')]
    if not idx:
        continue
    rel = list(map(float, ls[idx[0] + 1].strip(' []').split()))
    if abs(rel[0] - (x - cx)) > 1e-3 or abs(rel[1] - (y - cy)) > 1e-3:
        print('unexpected pose', k, rel); continue
    phys = top + rel[2] - RB                          # model pose is pure translation
    res.append((x, y, phys, bil(x, y), bil(x, y, True), tri(x, y)))
res = np.array(res)
if len(res) == 0:
    print('NO DATA'); sys.exit(1)
ok = res[:, 2] > -5
for name, col in (('bilinear row0=+y (used by wheel_contact)', 3), ('bilinear y-flipped', 4), ('triangles row0=+y', 5)):
    d = (res[ok, 2] - res[ok, col]) * 1e3
    print(f'{name:42s} physics - lookup: median {np.median(d):7.1f} mm  p5 {np.percentile(d, 5):7.1f}  p95 {np.percentile(d, 95):7.1f}  '
          f'|d|<5mm {np.mean(np.abs(d) < 5) * 100:5.1f} %', flush=True)
print('REPORT n=%d' % ok.sum())
np.savetxt('/tmp/claude-1000/s/866732605056/scratchpad/probe_res.txt', res, fmt='%.4f',
           header='x y phys_surface bil bil_flip tri')
