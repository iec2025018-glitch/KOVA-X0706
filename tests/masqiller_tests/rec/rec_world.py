#!/usr/bin/env python3
"""rec_world.py <world.sdf> [opts]: add the two RECORDING cameras to a COPY of a world SDF (25 Dec, headless recorder).

  rec_cam_fixed   static model beside the lane, aimed at the section [--seg ua,ub] (the section overview)
  rec_cam_follow  free model (no collision, no visual, gravity off) that sim_rec.py moves behind/above the robot with
                  /world/<w>/set_pose; it never touches the robot or the terrain, the physics only carries it

Both are plain gz camera sensors (rendered by the world's own Sensors system, ogre2, --headless-rendering): no GUI.
No visuals or collisions are added, so the robot's own sensors (depth camera, lidar) see exactly the same world.
Lane frame (u ahead, v left) = the demo_reconf.py lane: --lane x0,y0,heading_deg. Ground height: --dem (Yosemite DEM,
same bilinear lookup as planning/demo/make_yosemite_reconf.py) or flat --z0.
Writes the SDF in place (or to --out) and prints one JSON line (camera poses, topics) that sim_rec.py takes as --cams.
"""
import argparse, json, math, os, sys
ap = argparse.ArgumentParser()
ap.add_argument('sdf'); ap.add_argument('--out'); ap.add_argument('--lane', default='35,-29,242.5')
ap.add_argument('--seg', default='6.5,11.5'); ap.add_argument('--dem', action='store_true'); ap.add_argument('--z0', type=float, default=0.0)
ap.add_argument('--main', default='960x540'); ap.add_argument('--inset', default='384x216'); ap.add_argument('--rate', type=float, default=10.0)
ap.add_argument('--hfov', type=float, default=1.3); ap.add_argument('--follow-hfov', type=float, default=1.25)
ap.add_argument('--side', default='auto', help='left|right|auto (auto: the side whose ground is nearest lane height)')
ap.add_argument('--start', default=None, help='u,v of the spawn (initial follow-cam pose); default seg start')
a = ap.parse_args()
x0, y0, hd = (float(s) for s in a.lane.split(',')); HD = math.radians(hd); CX, SX = math.cos(HD), math.sin(HD)
ua, ub = (float(s) for s in a.seg.split(','))
if a.dem:
    import numpy as np
    dem = np.load(os.path.expanduser('~/ros2_ws/src/swerve_sim_env/data/yosemite_real/dem_core.npy')).astype(float) - 1203

    def gxy(x, y):
        i, j = 599.5 - y, x + 599.5; ia, jb = int(i), int(j); f, g = i - ia, j - jb
        return (1 - f) * ((1 - g) * dem[ia, jb] + g * dem[ia, jb + 1]) + f * ((1 - g) * dem[ia + 1, jb] + g * dem[ia + 1, jb + 1])
else:
    def gxy(x, y):
        return a.z0


def w(u, v):
    return x0 + u * CX - v * SX, y0 + u * SX + v * CX


def g(u, v):
    return gxy(*w(u, v))


def look(p, q):
    """roll/pitch/yaw of a camera at p looking at q (gz camera looks along +x; +pitch = nose down)."""
    dx, dy, dz = (q[i] - p[i] for i in range(3))
    return 0.0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx)


uc = (ua + ub) / 2; width = (ub - ua) + 1.6
D = width / 2 / math.tan(a.hfov / 2)                       # distance so the whole section fits the frame width
D = max(2.5, min(D, 14.0))
lane_z = g(uc, 0.0)
side = {'left': 1, 'right': -1}.get(a.side)
if side is None:                                           # flatter shoulder = fewer chances of a bank filling the view
    side = min((1, -1), key=lambda s: abs(max(g(uc - 0.1 * width, s * D * f) for f in (0.5, 0.75, 1.0)) - lane_z))
cu, cv = uc - 0.12 * width, side * D                       # slightly behind the middle: the robot drives into the view
cz = max(g(cu, cv), lane_z) + 0.45 * D + 0.6
fx, fy = w(cu, cv); tx, ty = w(uc, 0.0)
fr, fp, fyaw = look((fx, fy, cz), (tx, ty, lane_z + 0.1))
su, sv = (float(s) for s in a.start.split(',')) if a.start else (ua, 0.0)
sx, sy = w(su - 1.5, sv); sz = g(su, sv) + 0.85
_, sp, syaw = look((sx, sy, sz), (*w(su, sv), g(su, sv) + 0.1))
mw, mh = (int(s) for s in a.main.split('x')); iw, ih = (int(s) for s in a.inset.split('x'))


def cam(name, topic, W, H, fov, far):
    return (f'<sensor name="{name}" type="camera"><always_on>true</always_on><update_rate>{a.rate:g}</update_rate>'
            f'<visualize>false</visualize><topic>{topic}</topic><camera><horizontal_fov>{fov:g}</horizontal_fov>'
            f'<image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>'
            f'<clip><near>0.05</near><far>{far:g}</far></clip></camera></sensor>')


models = (f'\n<!-- rec_world.py (headless recorder, REC=1): cameras only, no visual / collision -->\n'
          f'<model name="rec_cam_fixed"><static>true</static><pose>{fx:.3f} {fy:.3f} {cz:.3f} {fr:.4f} {fp:.4f} {fyaw:.4f}</pose>'
          f'<link name="link">{cam("cam", "/rec/fixed", iw, ih, a.hfov, 200)}</link></model>\n'
          f'<model name="rec_cam_follow"><pose>{sx:.3f} {sy:.3f} {sz:.3f} 0 {sp:.4f} {syaw:.4f}</pose>'
          f'<link name="link"><gravity>false</gravity><inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy>'
          f'<izz>1e-5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
          f'{cam("cam", "/rec/follow", mw, mh, a.follow_hfov, 120)}</link></model>\n')
t = open(a.sdf).read()
if 'rec_cam_fixed' in t:
    sys.exit('rec_world: cameras already in ' + a.sdf)
assert t.count('</world>') == 1, 'rec_world: need exactly one </world>'
open(a.out or a.sdf, 'w').write(t.replace('</world>', models + '</world>'))
print(json.dumps(dict(fixed=dict(pose=[round(v, 4) for v in (fx, fy, cz, fr, fp, fyaw)], topic='/rec/fixed', size=[iw, ih]),
                      follow=dict(model='rec_cam_follow', topic='/rec/follow', size=[mw, mh]),
                      lane=[x0, y0, hd], seg=[ua, ub], side='left' if side > 0 else 'right', dist=round(D, 2))))
