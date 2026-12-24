#!/usr/bin/env python3
"""reconf_demo.sdf: course for the live width/height view (based on research/reconfig_bt/worlds/gen_mixed_course.py).
One lane along +x, driven out and back. Deck top 0.25 m, friction 1.0.
  passage A  620 mm, x 2.5..3.7       rocks      80-90 mm high in the belly band, x 7.5..9.0
  side slope 20 deg, x 14..16 (twisted transitions 12.5..14 and 16..17.5)     passage B  560 mm, x 21..22.2"""
import math, os, sys
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/research/reconfig_bt/worlds'))
import gen_mixed_course as g
D = g.DECK
GREY, RED, EARTH = (0.46, 0.47, 0.45), (0.72, 0.25, 0.18), (0.62, 0.48, 0.30)
parts = []


def deck(n, a, b):
    parts.append(g.box(n, (a + b) / 2, 0, D / 2, b - a, 3.0, D, colour=GREY))


deck('deck_a', -1.8, 12.5); deck('deck_b', 17.5, 27.0)
for nm, x0, x1, gap in (('a', 2.5, 3.7, 0.62), ('b', 21.0, 22.2, 0.56)):
    for s in (1, -1):
        parts.append(g.box(f'wall_{nm}{"lr"[s < 0]}', (x0 + x1) / 2, s * (gap / 2 + 0.1), D + 0.14, x1 - x0, 0.2, 0.28, colour=RED))
for i, (x, y, h, yaw) in enumerate(((7.6, 0.0, 0.085, .2), (8.0, 0.01, 0.09, -.3), (8.45, -0.01, 0.08, .15), (8.9, 0.0, 0.09, -.1))):
    b = g.box(f'rock_{i}', x, y, D + h / 2, 0.16, 0.08, h, colour=(0.25, 0.23, 0.2))
    parts.append(b.replace('0.000000 0.000000 0</pose>', f'0 0 {yaw}</pose>'))


def board(n, a, b, phi):
    s = g.board(n, a, b, phi, width=1.4)
    parts.append(s.replace('0.60 0.50 0.35', '%.2f %.2f %.2f' % EARTH))


N, L, PHI = 25, 0.06, 20.0
for k in range(N):
    board(f'in_{k:02d}', 12.5 + k * L, 12.5 + (k + 1) * L, PHI * (k + 1) / (N + 1))
    board(f'out_{k:02d}', 16 + k * L, 16 + (k + 1) * L, PHI * (N - k) / (N + 1))
board('slope', 14.0, 16.0, PHI)
src = open(os.path.expanduser('~/swerve_metrics/research/reconfig_bt/worlds/reconfig_mixed.sdf')).read()
head, rest = src.split('<model name="course">')
head = head[head.index('<sdf'):].replace('reconfig_mixed', 'reconf_demo').replace('<cast_shadows>true', '<cast_shadows>true').replace('<size>40 20</size>', '<size>80 40</size>').replace('0.6 0.6 0.6 1', '0.35 0.42 0.30 1')
print('<?xml version="1.0"?>\n' + head + '<model name="course">\n<static>true</static><link name="link">\n' + ''.join(parts) + '</link></model></world></sdf>')
