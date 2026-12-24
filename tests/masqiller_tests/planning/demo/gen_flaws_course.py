#!/usr/bin/env python3
"""flaws_demo.sdf: course that makes known weaknesses of the sim visible (shortcomings showcase, planning/demo).
Everything on a plain, untextured grey floor (visual odometry / terrain recogniser have nothing to work with). Lane along +x:
  box behind the start (x -0.8): reversing into it, there is no rear depth camera
  passage 620 mm, x 2.0..3.2 (walls)          'grass' x 5.5..6.2: thin green stalks, VISUAL ONLY (no collision)
  ramp 5 deg up, x 8.5..10.0 (the 330 rpm motor's climb limit is ~3.2 deg), plateau x 10.0..14.0"""
import math, os, random, sys
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/research/reconfig_bt/worlds'))
import gen_mixed_course as g
GREY, RED = (0.55, 0.55, 0.55), (0.72, 0.25, 0.18)
p = []
p.append(g.box('rear_box', -0.80, 0, 0.06, 0.25, 1.0, 0.12, colour=(0.2, 0.3, 0.7)))
for s in (1, -1):
    p.append(g.box(f'wall_{"lr"[s < 0]}', 2.6, s * (0.31 + 0.1), 0.14, 1.2, 0.2, 0.28, colour=RED))
a, L = math.radians(5.0), 1.5; H = L * math.tan(a); T = 0.3
cx = 8.5 + L / 2 * math.cos(a) + T / 2 * math.sin(a); cz = L / 2 * math.sin(a) - T / 2 * math.cos(a)
p.append(g.box('ramp', cx, 0, cz, L / math.cos(a) + 0.0, 1.6, T, pitch=-a, colour=(0.5, 0.5, 0.5)))
p.append(g.box('plateau', 12.0 + 0.0, 0, H / 2, 4.0, 1.6, H, colour=(0.5, 0.5, 0.5)))
random.seed(3); grass = []
for i in range(70):
    x, y, h = random.uniform(5.5, 6.2), random.uniform(-0.7, 0.7), random.uniform(0.18, 0.32)
    grass.append(f'<visual name="stalk_{i}"><pose>{x:.3f} {y:.3f} {h / 2:.3f} {random.uniform(-.2, .2):.2f} {random.uniform(-.2, .2):.2f} 0</pose>'
                 f'<geometry><cylinder><radius>0.012</radius><length>{h:.3f}</length></cylinder></geometry>'
                 '<material><ambient>0.45 0.6 0.2 1</ambient><diffuse>0.45 0.6 0.2 1</diffuse></material></visual>\n')
src = open(os.path.expanduser('~/swerve_metrics/research/reconfig_bt/worlds/reconfig_mixed.sdf')).read()
head = src.split('<model name="course">')[0]
head = head[head.index('<sdf'):].replace('reconfig_mixed', 'flaws_demo').replace('<size>40 20</size>', '<size>60 30</size>').replace('0.6 0.6 0.6 1', '0.55 0.55 0.55 1')
print('<?xml version="1.0"?>\n' + head + '<model name="course"><static>true</static><link name="link">\n' + ''.join(p) + '</link></model>\n'
      '<model name="grass_visual_only"><static>true</static><link name="link">\n' + ''.join(grass) + '</link></model></world></sdf>')
