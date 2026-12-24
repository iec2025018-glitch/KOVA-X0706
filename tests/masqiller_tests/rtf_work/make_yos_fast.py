#!/usr/bin/env python3
"""make_yos_fast.py <in.sdf> <out.sdf> [R_m]: opt-in 'yosemite fast' copy of the demo Yosemite world.

Drops every mesh collision (terrain class tiles, rocks) whose xy extent stays more than R (default 50) m from the demo
route (start 35, -29, heading 242.5 deg, 24.6 m: demo_reconf.py 'yosemite_reconf'). Visuals are kept, so camera images
and the GUI look the same; inside R the contact geometry is identical, so the robot's physics on the lane is unchanged.
Outside R the ground has no collision (the demo never drives there). Primitive collisions (boxes, cylinders) are kept.
"""
import math, os, re, sys
import xml.etree.ElementTree as ET

SH = os.path.expanduser('~/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/models/yosemite_real')
A = (35.0, -29.0); H = math.radians(242.5); B = (A[0] + 24.6 * math.cos(H), A[1] + 24.6 * math.sin(H))


def extent(uri):
    xs, ys = [], []
    for l in open(os.path.join(SH, uri[len('model://'):])):
        if l.startswith('v '):
            a = l.split(); xs.append(float(a[1])); ys.append(float(a[2]))
    return min(xs), max(xs), min(ys), max(ys)


def dist(x0, x1, y0, y1):
    best = 1e9
    for k in range(51):
        px = A[0] + (B[0] - A[0]) * k / 50; py = A[1] + (B[1] - A[1]) * k / 50
        best = min(best, math.hypot(max(x0 - px, 0, px - x1), max(y0 - py, 0, py - y1)))
    return best


def main():
    src, dst = sys.argv[1], sys.argv[2]; R = float(sys.argv[3]) if len(sys.argv) > 3 else 50.0
    txt = open(src).read()
    drop = set()
    for m in re.finditer(r'<collision name="([^"]+)">(?:(?!</collision>).)*?<mesh><uri>([^<]+)</uri>', txt, re.S):
        if dist(*extent(m.group(2))) > R:
            drop.add(m.group(1))
    n0 = txt.count('<collision ')
    out = re.sub(r'<collision name="([^"]+)">.*?</collision>\s*', lambda m: '' if m.group(1) in drop else m.group(0),
                 txt, flags=re.S)
    i = out.index('?>') + 2 if out.startswith('<?xml') else 0
    note = (f'\n<!-- yosemite fast (rtf_work make_yos_fast.py): {len(drop)} of {n0} collisions dropped, the mesh collisions '
            f'more than {R:g} m from the demo route; visuals unchanged -->')
    open(dst, 'w').write(out[:i] + note + out[i:])
    ET.parse(dst)                              # still valid XML
    print(f'{dst}: dropped {len(drop)} of {n0} collisions ({R:g} m)')


if __name__ == '__main__':
    main()
