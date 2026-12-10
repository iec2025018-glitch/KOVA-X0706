#!/usr/bin/env python3
"""2D lidar mount + D435i ground-visibility study (MOUNT_STUDY.md decisions 1, 2 and 6).

2D lidar: generic 360 deg single-plane lidar, RPLIDAR A1M8-class placeholder (0.15-12 m, 1 deg, ~1 % noise).
  * minimum scan-plane height that clears every robot part (CAD visual meshes, all widths -0.120/0/+0.108 m,
    lifts 0/0.08 m, steering 0/+-90 deg) by a +-1 deg margin (beam divergence + mounting tolerance), per mount x;
  * free azimuth of a low front-bumper alternative (plane 0.20-0.30 m) at every width (raster, +-1 deg band);
  * phantom-floor distance vs body pitch for candidate plane heights.
D435i: which ground points 0.0-2.5 m ahead of the chassis front are seen (depth 87x58 deg, colour 69x42 deg,
  camera pitched 15 deg) with the robot's own parts as occluders, at lift 0 and 80 mm; plus what-if variants.
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_study import NA, NE, RES, Study, az_c, el_c, raster  # noqa: E402
from sensor_audit import q_of, rpy_matrix  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
MARGIN = math.radians(1.0)
WIDTHS = (-0.120, 0.0, 0.108)
LIFTS = (0.0, 0.08)
STEERS = (0.0, math.pi / 2, -math.pi / 2)
CHASSIS_FRONT = 0.200
res = {}
st = Study()
rob = st.rob

# ---------------------------------------------------------------- 1. minimum plane height on top of the robot
print('== 2D lidar: minimum scan-plane height (base_link z, and above ground at lift 0 / 80) ==')
mounts = {'L2 spot (x -0.06)': (-0.06, 0.0), 'centre (x 0)': (0.0, 0.0), 'rear (x -0.12)': (-0.12, 0.0),
          'over the camera (x +0.085)': (0.085, 0.0)}
hmin = {k: -1.0 for k in mounts}
worst = {k: None for k in mounts}
tallest = {}
for w in WIDTHS:
    for lift in LIFTS:
        for steer in STEERS:
            T = rob.fk(q_of(w, lift, steer))
            Bi = np.linalg.inv(T['base_link'])
            for _, name, tri in rob.meshes(T):
                if name.startswith('Lidar_L2'):
                    continue
                p = tri.reshape(-1, 3) @ Bi[:3, :3].T + Bi[:3, 3]
                tallest[name] = max(tallest.get(name, -9), p[:, 2].max())
                for k, (mx, my) in mounts.items():
                    r = np.hypot(p[:, 0] - mx, p[:, 1] - my)
                    need = p[:, 2] + r * math.tan(MARGIN)
                    i = need.argmax()
                    if need[i] > hmin[k]:
                        hmin[k] = float(need[i]); worst[k] = (name, float(r[i]), float(p[i, 2]), w, lift)
top = sorted(tallest.items(), key=lambda kv: -kv[1])[:6]
print('  tallest parts (base_link z, mm): ' + ', '.join(f'{n} {z*1000:.0f}' for n, z in top))
res['tallest_base_mm'] = {n: z * 1000 for n, z in top}
res['plane_min'] = {}
for k in mounts:
    n, r, z, w, lift = worst[k]
    print(f'  {k:28s}: plane >= base z {hmin[k]*1000:.0f} mm = {(hmin[k]+0.12)*1000:.0f} / {(hmin[k]+0.2)*1000:.0f} mm above ground'
          f' (lift 0 / 80); limiting part {n} at r {r*1000:.0f} mm, z {z*1000:.0f} mm')
    res['plane_min'][k] = dict(base_mm=hmin[k] * 1000, ground0_mm=(hmin[k] + 0.12) * 1000, ground80_mm=(hmin[k] + 0.2) * 1000,
                               part=n, r_mm=r * 1000)

# ---------------------------------------------------------------- 2. band raster: free azimuth for candidate mounts
print('\n== 2D lidar: free azimuth of the scan plane (+-1 deg band), all widths, lifts, steering ==')
band = (np.abs(el_c) <= 1.0)[:, None] & np.ones((1, NA), bool)
cands = {'top, plane 0.53 m (base z 0.410)': (-0.06, 0.410), 'top, plane 0.58 m (base z 0.460)': (-0.06, 0.460),
         'top, plane 0.50 m (below the cradle top)': (-0.06, 0.380),
         'front bumper, plane 0.30 m (x 0.215)': (0.215, 0.180), 'front bumper, plane 0.20 m (x 0.215)': (0.215, 0.080)}
res['band'] = {}
for k, (mx, mz) in cands.items():
    rows = []
    for w in WIDTHS:
        for lift in LIFTS:
            blocked = np.zeros(NA, bool)
            names = {}
            for steer in STEERS:
                T, ps = st.parts(w, lift, steer)
                origin = (T['base_link'] @ np.array([mx, 0, mz, 1]))[:3]
                for name, tri in ps:
                    m = raster(tri, origin) & band
                    if m.any():
                        cols = m.any(0)
                        blocked |= cols
                        names[name] = names.get(name, 0) + int(cols.sum())
            free = 100 * (1 - blocked.mean())
            # largest contiguous free sector containing az 0 (forward)
            rows.append(dict(width=w, lift=lift, free_pct=free, parts=sorted(names, key=lambda n: -names[n])[:5]))
            print(f'  {k:40s} w {w:+.3f} lift {lift:.2f}: free {free:5.1f} % of 360 deg; blocked by {rows[-1]["parts"]}')
    res['band'][k] = rows

# ---------------------------------------------------------------- 3. pitch sensitivity
print('\n== 2D lidar: phantom floor distance h / tan(pitch) (m) ==')
res['pitch'] = {}
pitches = (1, 2, 3, 4, 5, 6, 8, 10, 12, 15)
for h in (0.53, 0.58, 0.63, 0.30, 0.20):
    for lift in LIFTS:
        hh = h + lift
        d = {p: hh / math.tan(math.radians(p)) for p in pitches}
        p5 = math.degrees(math.atan(hh / 5.0))
        p12 = math.degrees(math.atan(hh / 12.0))
        res['pitch'][f'{h:.2f}+{lift:.2f}'] = dict(h=hh, d=d, pitch_5m=p5, pitch_12m=p12)
        print(f'  plane {hh:.2f} m: ' + ' '.join(f'{p}deg {v:.1f}' for p, v in d.items()) +
              f' | floor inside 5 m from {p5:.1f} deg, inside 12 m (range max) from {p12:.1f} deg')
WB = 2 * 0.1403
print('  body pitch from a step under both front (or rear) wheels, wheelbase %.3f m: ' % WB +
      ', '.join(f'{s*1000:.0f} mm -> {math.degrees(math.asin(s / WB)):.1f} deg' for s in (0.02, 0.04, 0.06, 0.08)))
res['step_pitch'] = {f'{s*1000:.0f}': math.degrees(math.asin(s / WB)) for s in (0.02, 0.04, 0.06, 0.08)}

# ---------------------------------------------------------------- 4. D435i ground visibility
print('\n== D435i: ground seen ahead of the chassis front (x = 0.20 m) ==')
CAMS = {'depth 87x58': (87.0, 58.0), 'colour 69x42': (69.0, 42.0)}


def cam_ground(lift, cam_xyz, pitch_deg, w=0.0, steer=0.0, xs=np.arange(0.0, 2.51, 0.01), ys=None):
    T, ps = st.parts(w, lift, steer)
    B = T['base_link']
    origin = (B @ np.append(cam_xyz, 1))[:3]
    blocked = np.zeros((NE, NA), bool)
    for name, tri in ps:
        if name.startswith('VISION'):
            continue                      # the camera's own cradle/yoke is behind the lens
        blocked |= raster(tri, origin)
    half_track = 0.238 + w
    ys = np.linspace(-half_track - 0.04, half_track + 0.04, 25) if ys is None else ys
    X, Y = np.meshgrid(CHASSIS_FRONT + xs, ys, indexing='ij')
    G = np.stack([X, Y, np.full_like(X, -lift)], -1)          # ground points (base_footprint)
    d = G - origin
    az = np.degrees(np.arctan2(d[..., 1], d[..., 0]))
    el = np.degrees(np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1])))
    j = np.clip(((az + 180) / RES).astype(int), 0, NA - 1)
    i = np.clip(((90 - el) / RES).astype(int), 0, NE - 1)
    occl = blocked[i, j]
    Rc = B[:3, :3] @ rpy_matrix(0, math.radians(pitch_deg), 0)
    dc = d @ Rc                                                 # camera frame, x = optical axis
    out = {}
    for cn, (hf, vf) in CAMS.items():
        inside = (dc[..., 0] > 0) & (np.degrees(np.abs(np.arctan2(dc[..., 1], dc[..., 0]))) <= hf / 2) & \
                 (np.degrees(np.abs(np.arctan2(dc[..., 2], dc[..., 0]))) <= vf / 2)
        seen = inside & ~occl
        centre = seen[:, len(ys) // 2]
        full = seen.all(1)                                      # whole track width (+-40 mm) seen
        def first(a):
            k = np.where(a)[0]
            return float(xs[k[0]]) if len(k) else None
        def last_cont(a, start):
            if start is None:
                return None
            k0 = int(round(start / 0.01))
            k = k0
            while k + 1 < len(a) and a[k + 1]:
                k += 1
            return float(xs[k])
        nc, nf = first(centre), first(full)
        # why the centre line is not seen near the robot: FoV or occlusion
        k0 = 0
        reason = 'fov' if not inside[k0, len(ys) // 2] else ('occluded' if occl[k0, len(ys) // 2] else 'seen')
        out[cn] = dict(near_centre=nc, near_full_track=nf, far_full_track=last_cont(full, nf),
                       pct_0p3_2=float(seen[(xs >= 0.3) & (xs <= 2.0)].mean() * 100), at_front=reason,
                       occluded_pct_0p3_2=float((inside & occl)[(xs >= 0.3) & (xs <= 2.0)].mean() * 100))
    return out, origin[2] + lift


CAM0 = np.array([0.102474, 0.0, 0.386315])
variants = {'current (x 0.102, 15 deg)': (CAM0, 15.0),
            'current, pitch 25 deg': (CAM0, 25.0),
            'at chassis front (x 0.215), 15 deg': (CAM0 + [0.1125, 0, 0], 15.0),
            'at chassis front, 25 deg': (CAM0 + [0.1125, 0, 0], 25.0),
            'at chassis front, 30 deg': (CAM0 + [0.1125, 0, 0], 30.0)}
res['camera'] = {}
for vn, (cxyz, pitch) in variants.items():
    for lift in LIFTS:
        for w in ((0.0,) if vn.startswith('at') or 'pitch' in vn else WIDTHS):
            o, hc = cam_ground(lift, cxyz, pitch, w)
            res['camera'][f'{vn} | lift {lift:.2f} | w {w:+.3f}'] = dict(height=hc, **o)
            f = lambda v: '-' if v is None else f'{v:.2f}'  # noqa: E731
            print(f'  {vn:36s} lift {lift:.2f} w {w:+.3f} cam {hc:.3f} m: ' + ' | '.join(
                f'{cn}: centre from {f(r["near_centre"])}, full track {f(r["near_full_track"])}..{f(r["far_full_track"])} m'
                f' ahead of the front; 0.3-2 m seen {r["pct_0p3_2"]:.0f} % (robot-occluded {r["occluded_pct_0p3_2"]:.0f} %)'
                for cn, r in o.items()))
json.dump(res, open(os.path.join(OUT, 'lidar2d_camera.json'), 'w'), indent=1, default=float)
