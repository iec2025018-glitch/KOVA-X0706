#!/usr/bin/env python3
"""make_yos_fast.py <in.sdf> <out.sdf> [R_m]: opt-in 'yosemite fast' copy of the Yosemite reconf world.

Drops every mesh collision (terrain-class tiles, rocks) whose xy extent stays more than R m (default 50) from all
of the driven lanes:
  - the demo lane (start 35, -29, heading 242.5 deg, 24.6 m: demo_reconf.py 'yosemite_reconf');
  - the risk-suite meadow lane (start 28, -28, heading 60 deg, 15 m).
More lanes can be added with MASQ_YOS_LANES="x,y,heading_deg,length;...".

Visuals are kept, so camera and lidar images and the GUI look the same. Inside R the contact geometry is
identical, so the robot's physics on the lanes does not change. Outside R the ground has no collision, because
no test drives there. Primitive collisions (boxes, cylinders) are kept.

Usage: ros2 run masqiller_sim_perf make_yos_fast.py yosemite_reconf.sdf yosemite_reconf_fast.sdf
Run it after make_yosemite_reconf.py, which rewrites the base world.
"""
import math, os, re, sys
import xml.etree.ElementTree as ET

MODELS = os.path.expanduser('~/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/models/yosemite_real')
LANES = [(35.0, -29.0, 242.5, 24.6), (28.0, -28.0, 60.0, 15.0)]
if os.environ.get('MASQ_YOS_LANES'):
    LANES += [tuple(float(v) for v in s.split(',')) for s in os.environ['MASQ_YOS_LANES'].split(';') if s.strip()]
PTS = [(x + l * math.cos(math.radians(h)) * k / 50, y + l * math.sin(math.radians(h)) * k / 50)
       for x, y, h, l in LANES for k in range(51)]


def extent(uri):
    xs, ys = [], []
    for line in open(os.path.join(MODELS, uri[len('model://'):])):
        if line.startswith('v '):
            a = line.split(); xs.append(float(a[1])); ys.append(float(a[2]))
    return min(xs), max(xs), min(ys), max(ys)


def dist(x0, x1, y0, y1):
    return min(math.hypot(max(x0 - px, 0, px - x1), max(y0 - py, 0, py - y1)) for px, py in PTS)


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
    note = (f'\n<!-- yosemite fast (masqiller_sim_perf make_yos_fast.py, from {os.path.basename(src)}): {len(drop)} of '
            f'{n0} collisions dropped, the mesh collisions more than {R:g} m from lanes {LANES}; visuals unchanged -->')
    tmp = dst + '.tmp'
    open(tmp, 'w').write(out[:i] + note + out[i:])
    ET.parse(tmp)                              # still valid XML
    os.replace(tmp, dst)
    print(f'{dst}: dropped {len(drop)} of {n0} collisions ({R:g} m, {len(LANES)} lanes)')


if __name__ == '__main__':
    main()
