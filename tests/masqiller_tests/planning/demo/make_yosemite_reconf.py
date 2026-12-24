#!/usr/bin/env python3
"""yosemite_reconf.sdf: yosemite_demo.sdf (1:1 Yosemite road) + obstacles ADDED for the width/height view (not in the real valley).
Lane: origin (35, -29), heading 242.5 deg, 24 m of flat road. In lane coordinates (u ahead, v left):
  logs   two fallen logs, u 2.8..4.0, 620 mm apart          rocks  granite, 80-90 mm high, in the belly band, u 8.6..10.0
  bank   earth bank 15 deg, u 17.58..19.08 (twisting 0 -> 15 -> 0 deg over u 12.6..17.58 and 19.08..24.06), hinged at v = -0.36"""
import math, os
import numpy as np
X0, Y0, HD = 35.0, -29.0, math.radians(242.5); CX, SX = math.cos(HD), math.sin(HD)
dem = np.load(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/data/yosemite_real/dem_core.npy')).astype(float) - 1203


def w(u, v):
    return X0 + u * CX - v * SX, Y0 + u * SX + v * CX


def gz(u, v):
    x, y = w(u, v); i, j = 599.5 - y, x + 599.5; a, b = int(i), int(j); f, g = i - a, j - b
    return (1 - f) * ((1 - g) * dem[a, b] + g * dem[a, b + 1]) + f * ((1 - g) * dem[a + 1, b] + g * dem[a + 1, b + 1])


def part(n, u, v, z, geo, col, r=0.0, p=0.0, yaw=0.0, mu=0.85):
    x, y = w(u, v); pose = f'<pose>{x:.4f} {y:.4f} {z:.4f} {r:.6f} {p:.6f} {HD + yaw:.6f}</pose>'; c = ' '.join(map(str, col))
    g = f'<geometry>{geo}</geometry>'
    return (f'<collision name="{n}">{pose}{g}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n'
            f'<visual name="{n}_v">{pose}{g}<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.03 0.03 0.03 1</specular></material></visual>\n')


o = []
for s in (1, -1):                                   # cylinder axis (z) laid along the lane: pitch 90 deg
    v = s * (0.31 + 0.15)
    o.append(part(f'log_{"lr"[s < 0]}', 3.4, v, gz(3.4, v) + 0.14, '<cylinder><radius>0.15</radius><length>1.2</length></cylinder>', (0.33, 0.22, 0.13), p=math.pi / 2))
for i, (u, v, h, yaw) in enumerate(((8.7, 0.0, 0.085, .2), (9.1, 0.01, 0.09, -.3), (9.5, -0.01, 0.08, .4), (9.9, 0.0, 0.09, -.1))):
    o.append(part(f'rock_{i}', u, v, gz(u, v) - 0.02, f'<ellipsoid><radii>0.10 0.055 {h + 0.02:.3f}</radii></ellipsoid>', (0.55, 0.54, 0.52), yaw=yaw))
N, L, PHI, VP, WID, T = 83, 0.06, 15.0, -0.36, 1.45, 0.4


def board(n, a, b, deg, k):
    p = math.radians(deg); s = WID / 2 - 0.12; u = (a + b) / 2     # top plane through v = VP at road height
    v = VP + s * math.cos(p) + T / 2 * math.sin(p); z = gz(u, VP) + 0.004 + s * math.sin(p) - T / 2 * math.cos(p)
    t = 0.92 + 0.08 * math.sin(k * 2.1)
    o.append(part(n, u, v, z, f'<box><size>{b - a:.4f} {WID} {T}</size></box>', tuple(round(q * t, 3) for q in (0.47, 0.36, 0.24)), r=p))


for k in range(N):
    board(f'in_{k:02d}', 12.6 + k * L, 12.6 + (k + 1) * L, PHI * (k + 1) / (N + 1), k)          # 12 Dec: 5 m twists (was 3 m): the
    board(f'out_{k:02d}', 19.08 + k * L, 19.08 + (k + 1) * L, PHI * (N - k) / (N + 1), k)      # rise read as a >3 deg grade -> crawl
for k in range(6):
    board(f'bank_{k}', 17.58 + k * .25, 17.58 + (k + 1) * .25, PHI, k)
D = os.path.dirname(os.path.abspath(__file__)); t = open(D + '/yosemite_demo.sdf').read(); assert t.count('</world>') == 1
open(D + '/yosemite_reconf.sdf', 'w').write(t.replace('</world>', '<model name="demo_obstacles"><static>true</static><link name="link">\n' + ''.join(o) + '</link></model>\n</world>'))
print('spawn z', round(gz(0, 0) + 0.2, 2), 'lane z', [round(gz(u, 0), 2) for u in range(0, 25, 3)])
