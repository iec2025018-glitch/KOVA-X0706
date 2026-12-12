#!/usr/bin/env python3
"""yosemite_demo.sdf for the live view: yosemite_core_fast with tree-trunk COLLISIONS kept only within 80 m of the road
route (67 of 7475). Visuals, ground collision and friction unchanged. The source world is not modified."""
import os, re
src = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/worlds/yosemite_real/yosemite_core_fast.sdf')
cx, cy, R = 27.5, -42.0, 80.0
def keep(m):
    p = re.search(r'<pose[^>]*>\s*([-\d.e]+)\s+([-\d.e]+)', m.group(0))
    return m.group(0) if (float(p[1]) - cx) ** 2 + (float(p[2]) - cy) ** 2 < R * R else ''
t = re.sub(r'<collision name="trunk_\d+">.*?</collision>', keep, open(src).read(), flags=re.S)
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'yosemite_demo.sdf'), 'w').write(t)
print('trunk collisions kept', len(re.findall(r'<collision name="trunk_', t)))
