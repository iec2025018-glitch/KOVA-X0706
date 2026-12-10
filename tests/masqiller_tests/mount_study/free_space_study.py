#!/usr/bin/env python3
"""Free-space map for the electronics (MOUNT_STUDY.md 8).

Every CAD visual mesh (v2 camera pose, plus the sim-only 2D lidar, rear camera and BMI088 boards as boxes) is voxelised in
base_link (5 mm) over the swept configurations: width -0.120 / 0 / +0.108, lift 0 / 40 / 80 mm, steer 0 / 45 / 90 deg.
A component fits where a box of its size plus a clearance contains no occupied voxel (3D summed-area table), and its centre
is not inside a closed solid (ray parity on the body-fixed parts). Keep-outs: nothing above base z 0.400 (2D lidar plane
0.420), nothing behind x -0.205 (rear camera view), nothing below the under-tray bottom.
Prints the best feasible poses for each component under its placement rule and writes free_space.json.
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_study import Study  # noqa: E402
from sensor_audit import tf  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
VOX = 0.005
LO = np.array([-0.25, -0.36, -0.13])
HI = np.array([0.25, 0.36, 0.46])
N = np.ceil((HI - LO) / VOX).astype(int)
CAM1 = (np.array([0.102474, 0, 0.386315]), 15.0)
CAM2 = (CAM1[0] + np.array([0.1125, 0, 0]), 30.0)
M = tf(CAM2[0], (0, math.radians(CAM2[1]), 0)) @ np.linalg.inv(tf(CAM1[0], (0, math.radians(CAM1[1]), 0)))
EXTRA_BOXES = {   # sim-only items (base_link centre, size)
    'lidar2d_body': ((-0.06, 0.0, 0.420 - 0.035 + 0.0275), (0.0968, 0.0703, 0.055)),
    'lidar2d_spacer': ((-0.06, 0.0, (0.323 + 0.385) / 2), (0.04, 0.04, 0.385 - 0.323)),
    'camera_rear': ((-0.206, 0.0, 0.300), (0.012, 0.025, 0.025)),
    'imu_plate': ((0.0, 0.0, 0.030), (0.030, 0.090, 0.025)),
}


def subdivide(tri, emax=0.004):
    out = []
    while len(tri):
        e = np.max(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2), axis=1)
        small = e <= emax
        out.append(tri[small])
        t = tri[~small]
        if not len(t):
            break
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tri = np.concatenate([np.stack(x, 1) for x in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    t = np.concatenate(out)
    return np.concatenate([t.reshape(-1, 3), t.mean(1)])


def mark(occ, pts):
    ijk = np.floor((pts - LO) / VOX).astype(int)
    ok = np.all((ijk >= 0) & (ijk < N), 1)
    ijk = ijk[ok]
    occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]] = True


def inside_parity(tris, p):
    """ray +z from p: odd crossings -> inside (Moller-Trumbore, vectorised)."""
    d = np.array([0.0, 0.0, 1.0])
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    h = np.cross(d, e2); a = (e1 * h).sum(1)
    ok = np.abs(a) > 1e-12
    f = np.zeros_like(a); f[ok] = 1 / a[ok]
    s = p - v0; u = f * (s * h).sum(1)
    q = np.cross(s, e1); v = f * (q * d).sum(1); t = f * (e2 * q).sum(1)
    hit = ok & (u >= 0) & (u <= 1) & (v >= 0) & (u + v <= 1) & (t > 0)
    return hit.sum() % 2 == 1


if __name__ == '__main__':
    st = Study()
    occ = np.zeros(N, bool)
    fixed_solids = {}
    REUSE = os.environ.get('REUSE') == '1' and os.path.exists(os.path.join(OUT, 'free_space_occ.npy'))
    if REUSE:      # search only, on the saved occupancy (body-fixed solids for the parity check from one configuration)
        T, ps = st.parts(0.0, 0.0, 0.0)
        Bi = np.linalg.inv(T['base_link'])
        fixed_solids = {n: tri @ Bi[:3, :3].T + Bi[:3, 3] for n, tri in ps if n in ('fixed_1', 'Under_tray_1', 'E_stop_1')}
        occ = np.unpackbits(np.load(os.path.join(OUT, 'free_space_occ.npy')))[:np.prod(N)].reshape(N).astype(bool)
    for w in (() if REUSE else (-0.120, 0.0, 0.108)):
        for lift in (0.0, 0.04, 0.08):
            for steer in (0.0, math.pi / 4, math.pi / 2):
                T, ps = st.parts(w, lift, steer)
                Bi = np.linalg.inv(T['base_link'])
                for n, tri in ps:
                    t = tri @ Bi[:3, :3].T + Bi[:3, 3]
                    if n.startswith('VISION'):
                        t = t @ M[:3, :3].T + M[:3, 3]
                    lo, hi = t.reshape(-1, 3).min(0), t.reshape(-1, 3).max(0)
                    if np.any(hi < LO) or np.any(lo > HI):
                        continue
                    if n in ('fixed_1', 'Under_tray_1', 'E_stop_1') and n not in fixed_solids:
                        fixed_solids[n] = t
                    mark(occ, subdivide(t))
                print('config', w, lift, round(math.degrees(steer)), 'occupied voxels', int(occ.sum()), flush=True)
    for n, (c, s) in (() if REUSE else EXTRA_BOXES.items()):
        c, s = np.array(c), np.array(s)
        i0 = np.floor((c - s / 2 - LO) / VOX).astype(int); i1 = np.ceil((c + s / 2 - LO) / VOX).astype(int)
        occ[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = True
    # keep-outs
    zc = LO[2] + (np.arange(N[2]) + 0.5) * VOX
    xc = LO[0] + (np.arange(N[0]) + 0.5) * VOX
    occ[:, :, zc > 0.400] = True
    occ[xc < -0.205] = True
    occ[:, :, zc < -0.056] = True          # under-tray bottom
    if not REUSE:
        np.save(os.path.join(OUT, 'free_space_occ.npy'), np.packbits(occ))
    S = np.zeros(N + 1, np.int32)
    S[1:, 1:, 1:] = occ.astype(np.int32).cumsum(0).cumsum(1).cumsum(2)

    def free_centres(size, clear):
        k = np.ceil((np.asarray(size) + 2 * clear) / VOX).astype(int)
        cnt = (S[k[0]:, k[1]:, k[2]:] - S[:-k[0], k[1]:, k[2]:] - S[k[0]:, :-k[1], k[2]:] - S[k[0]:, k[1]:, :-k[2]]
               + S[:-k[0], :-k[1], k[2]:] + S[:-k[0], k[1]:, :-k[2]] + S[k[0]:, :-k[1], :-k[2]] - S[:-k[0], :-k[1], :-k[2]])
        idx = np.argwhere(cnt == 0)
        return LO + (idx + k / 2.0) * VOX

    def not_inside(c):
        return not any(inside_parity(t, c) for t in fixed_solids.values())

    IMU = np.array([0.0, 0.0, 0.030])
    FOOT = os.environ.get('FOOTPRINT') == '1'     # only inside the chassis footprint (|x| <= 0.200, |y| <= 0.210)

    def in_foot(c, sz):
        return (not FOOT) or (abs(c[0]) + sz[0] / 2 <= 0.200 and abs(c[1]) + sz[1] / 2 <= 0.210)
    COMP = {   # name: (size, clearance, score(c) lower = better, filter(c))
        'lipo_5000': ((0.155, 0.048, 0.038), 0.003, lambda c: c[2] + 0.5 * np.hypot(c[0], c[1]), lambda c: True),
        'lipo_2200': ((0.105, 0.034, 0.024), 0.003, lambda c: c[2] + 0.5 * np.hypot(c[0], c[1]), lambda c: True),
        # devkit + 15 mm free above the fan intake; prefer far from the IMUs (heat), then near the rear (CSI to the rear camera)
        'jetson_orin_nano': ((0.103, 0.0905, 0.035 + 0.015), 0.003, lambda c: -np.linalg.norm(c - IMU) + 0.3 * abs(c[0] + 0.15),
                             lambda c: True),
        'teensy41': ((0.061, 0.018, 0.012), 0.002, lambda c: np.linalg.norm(c - IMU), lambda c: np.linalg.norm(c - IMU) > 0.03),
        # Pololu Dual VNH5019 (shield size 66 x 51 mm, ~20 mm with terminals and standoffs): far from the IMUs
        'vnh5019': ((0.066, 0.051, 0.020), 0.003, lambda c: -np.linalg.norm(c - IMU), lambda c: True),
    }
    res = {}
    for name, (size, clear, score, filt) in COMP.items():
        best = []
        for yaw90 in (False, True):
            sz = (size[1], size[0], size[2]) if yaw90 else size
            cs = free_centres(sz, clear)
            cs = [c for c in cs if filt(c) and in_foot(c, sz)]
            cs.sort(key=score)
            for c in cs[:4000]:
                if not_inside(c):
                    best.append((float(score(c)), c, yaw90, sz))
                    if len([b for b in best if b[2] == yaw90]) >= 5:
                        break
        best.sort(key=lambda b: b[0])
        res[name] = [dict(centre=[round(float(v), 4) for v in b[1]], yaw90=b[2], size=b[3], score=b[0],
                          dist_imu=float(np.linalg.norm(b[1] - IMU))) for b in best]
        print(f'\n{name} {size} clear {clear}:')
        for b in res[name]:
            print(f'  centre {np.round(np.array(b["centre"]) * 1000)} mm yaw90 {b["yaw90"]} score {b["score"]:.3f} '
                  f'dist to IMU A {b["dist_imu"] * 1000:.0f} mm', flush=True)
    json.dump(res, open(os.path.join(OUT, 'free_space_foot.json' if FOOT else 'free_space.json'), 'w'), indent=1, default=float)
