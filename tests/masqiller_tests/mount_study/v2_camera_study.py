#!/usr/bin/env python3
"""v2 mount follow-ups (MOUNT_STUDY.md 1, 6, 7):
  * D435i moved to the deck front edge (+0.1125 m x) and pitched 30 deg, cradle/yoke carried rigidly:
    minimum 2D-lidar scan plane over the moved cradle, and the camera's ground view at every width / lift;
  * rear camera (Raspberry Pi Camera Module 3 Wide, 102 x 67 deg at 16:9; 83 x 67 deg at 4:3) on the rear face:
    ground coverage behind the robot at every width / lift for a few heights / pitches, robot parts in view.
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_study import NA, NE, RES, Study, raster  # noqa: E402
from sensor_audit import q_of, rpy_matrix, tf  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
WIDTHS = (-0.120, 0.0, 0.108)
LIFTS = (0.0, 0.08)
st = Study()
res = {}
CACHE = {}
CAM1 = (np.array([0.102474, 0, 0.386315]), 15.0)
CAM2 = (CAM1[0] + np.array([0.1125, 0, 0]), 30.0)
M = tf(CAM2[0], (0, math.radians(CAM2[1]), 0)) @ np.linalg.inv(tf(CAM1[0], (0, math.radians(CAM1[1]), 0)))   # base_link


def parts_v2(w, lift, steer=0.0):
    T, ps = st.parts(w, lift, steer)
    B = T['base_link']
    Mw = B @ M @ np.linalg.inv(B)
    out = []
    for n, tri in ps:
        if n.startswith('VISION'):
            tri = tri @ Mw[:3, :3].T + Mw[:3, 3]
        out.append((n, tri))
    return T, out


# ---------------------------------------------------------------- lidar plane over the moved cradle
REAR_ONLY = os.environ.get('REAR_ONLY') == '1'      # rerun only the rear-camera section (IMX219-160 choice, 11 Dec)
if REAR_ONLY:
    res = json.load(open(os.path.join(OUT, 'v2_camera.json')))
hmin, lim = -1, None
for w in (() if REAR_ONLY else WIDTHS):
    for lift in LIFTS:
        T, ps = parts_v2(w, lift)
        Bi = np.linalg.inv(T['base_link'])
        for n, tri in ps:
            p = tri.reshape(-1, 3) @ Bi[:3, :3].T + Bi[:3, 3]
            r = np.hypot(p[:, 0] + 0.06, p[:, 1])
            need = p[:, 2] + r * math.tan(math.radians(1.0))
            i = need.argmax()
            if need[i] > hmin:
                hmin, lim = float(need[i]), (n, float(p[i, 2]), float(r[i]))
if not REAR_ONLY:
  print(f'v2 camera: 2D lidar plane at x -0.06 must be >= base z {hmin*1000:.0f} mm ({(hmin+0.12)*1000:.0f} / {(hmin+0.2)*1000:.0f} mm above'
      f' ground); limiting {lim[0]} top {lim[1]*1000:.0f} mm at r {lim[2]*1000:.0f} mm')
  res['plane_min_v2_base_mm'] = hmin * 1000
  res['plane_limit'] = lim


def ground_view(T, ps, cam_xyz, yaw, pitch, hf, vf, lift, w, exclude=('VISION',), rear=False, xs=np.arange(0.0, 2.51, 0.01)):
    B = T['base_link']
    origin = (B @ np.append(cam_xyz, 1))[:3]
    key = (w, lift, tuple(np.round(cam_xyz, 4)), exclude, id(ps))
    if key not in CACHE:
        CACHE.clear()
        blocked = np.zeros((NE, NA), bool)
        names = {}
        for n, tri in ps:
            if any(n.startswith(e) for e in exclude):
                continue
            m = raster(tri, origin)
            if m.any():
                blocked |= m
                names[n] = m
        CACHE[key] = (blocked, names)
    blocked, names = CACHE[key]
    half = 0.238 + w
    ys = np.linspace(-half - 0.04, half + 0.04, 25)
    sgn = -1 if rear else 1
    X, Y = np.meshgrid(sgn * (0.200 + xs), ys, indexing='ij')
    G = np.stack([X, Y, np.full_like(X, -lift)], -1)
    d = G - origin
    az = np.degrees(np.arctan2(d[..., 1], d[..., 0]))
    el = np.degrees(np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1])))
    j = np.clip(((az + 180) / RES).astype(int), 0, NA - 1)
    i = np.clip(((90 - el) / RES).astype(int), 0, NE - 1)
    occl = blocked[i, j]
    Rc = B[:3, :3] @ rpy_matrix(0, math.radians(pitch), yaw)
    dc = d @ Rc
    inside = (dc[..., 0] > 0) & (np.degrees(np.abs(np.arctan2(dc[..., 1], dc[..., 0]))) <= hf / 2) & \
             (np.degrees(np.abs(np.arctan2(dc[..., 2], dc[..., 0]))) <= vf / 2)
    seen = inside & ~occl
    full = seen.all(1)
    k = np.where(full)[0]
    nf = float(xs[k[0]]) if len(k) else None
    kc = np.where(seen[:, len(ys) // 2])[0]
    # robot parts inside the image: fraction of image pixels (raster directions inside the frustum)
    EL, AZ = np.meshgrid(np.radians(90 - (np.arange(NE) + 0.5) * RES), np.radians(-180 + (np.arange(NA) + 0.5) * RES), indexing='ij')
    D = np.stack([np.cos(EL) * np.cos(AZ), np.cos(EL) * np.sin(AZ), np.sin(EL)], -1) @ Rc
    fr = (D[..., 0] > 0) & (np.degrees(np.abs(np.arctan2(D[..., 1], D[..., 0]))) <= hf / 2) & \
         (np.degrees(np.abs(np.arctan2(D[..., 2], D[..., 0]))) <= vf / 2)
    wsa = np.cos(EL)
    robot_pct = float(100 * (wsa * (fr & blocked)).sum() / (wsa * fr).sum())
    in_view = sorted(((n, float(100 * (wsa * (fr & m)).sum() / (wsa * fr).sum())) for n, m in names.items() if (fr & m).any()),
                     key=lambda kv: -kv[1])[:4]
    return dict(centre_from=float(xs[kc[0]]) if len(kc) else None, full_track_from=nf,
                pct_0p3_2=float(seen[(xs >= 0.3) & (xs <= 2.0)].mean() * 100), robot_in_image_pct=robot_pct,
                parts=[(n, round(v, 2)) for n, v in in_view], cam_height=float(origin[2] + lift))


if not REAR_ONLY:
    print('\n== D435i v2 (front edge, 30 deg) ground view, all widths ==')
    res['d435i_v2'] = {}
for w in (() if REAR_ONLY else WIDTHS):
    for lift in LIFTS:
        T, ps = parts_v2(w, lift)
        for cn, (hf, vf) in (('depth', (87, 58)), ('colour', (69, 42))):
            r = ground_view(T, ps, CAM2[0], 0.0, CAM2[1], hf, vf, lift, w)
            res['d435i_v2'][f'{cn}|w{w:+.3f}|lift{lift:.2f}'] = r
            print(f'  {cn:6s} w {w:+.3f} lift {lift:.2f}: centre from {r["centre_from"]}, full track from {r["full_track_from"]} m;'
                  f' 0.3-2 m seen {r["pct_0p3_2"]:.0f} %; robot in image {r["robot_in_image_pct"]:.1f} % {r["parts"]}')

print('\n== rear camera ground view behind the rear face (x -0.20) ==')
res.setdefault('rear', {})
FOVS = {'16:9 640x360 (102x67)': (102.0, 67.0), '4:3 640x480 (83x67)': (82.9, 67.0)}
PITCHES = (20, 30, 40)
ZS = (0.300, 0.250)
if REAR_ONLY:
    # IMX219 160 deg (diagonal) lens on Jetson CSI: equidistant-like, ~128 x 96 deg (H x V) at 4:3. The sim camera is a pinhole
    # matched on the vertical: 640x480, HFOV 112 deg -> VFOV 96 deg (the image corners reach less far sideways than the lens).
    FOVS = {'IMX219-160 pinhole 640x480 (112x96)': (112.0, 96.0), 'IMX219-160 lens (128x96)': (128.0, 96.0)}
    PITCHES = (15, 20, 25, 30)
    ZS = (0.300,)
for zc in ZS:
    for w in WIDTHS:
        for lift in LIFTS:
            T, ps = st.parts(w, lift)
            for pitch in PITCHES:
                for fn, (hf, vf) in FOVS.items():
                    r = ground_view(T, ps, np.array([-0.210, 0.0, zc]), math.pi, pitch, hf, vf, lift, w, exclude=(), rear=True)
                    key = f'z{zc:.3f}|p{pitch}|{fn}|w{w:+.3f}|lift{lift:.2f}'
                    res['rear'][key] = r
                    if w in (0.0, 0.108) or True:
                        print(f'  z {zc:.3f} pitch {pitch} {fn:22s} w {w:+.3f} lift {lift:.2f} (cam {r["cam_height"]:.3f} m): centre from'
                              f' {r["centre_from"]}, full track from {r["full_track_from"]} m behind; 0.3-2 m {r["pct_0p3_2"]:.0f} %;'
                              f' robot {r["robot_in_image_pct"]:.1f} % {r["parts"]}', flush=True)
json.dump(res, open(os.path.join(OUT, 'v2_camera.json'), 'w'), indent=1, default=float)
