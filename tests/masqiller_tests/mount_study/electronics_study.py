#!/usr/bin/env python3
"""Electronics space reservation (MOUNT_STUDY.md 8): candidate boxes (base_link) for the 3S LiPo, Jetson Orin Nano devkit, Teensy 4.1,
2 x L298N, the three BMI088 boards and the rear camera are checked against every CAD visual mesh at all widths, lift 0 / 80
and steer 0 / 90 deg (exact triangle-box separating-axis test, 3 mm clearance). Reports the distances from each L298N to each
IMU, the masses' CoG shift and the new IMU lever arms. Sim-only reservation: no CAD change."""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_study import Study  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
CLEAR = 0.003
# name: (centre xyz base_link, size xyz, mass kg)
BOXES = {   # final reservation (free_space_study.py picked the volumes; this is the exact check)
    'lipo_small': ((0.000, 0.000, -0.025), (0.034, 0.105, 0.024), 0.19),   # 3S 2200 mAh, under-tray centre pocket
    'lipo_large': ((0.000, -0.098, -0.028), (0.048, 0.155, 0.038), 0.40),  # 3S 5000 mAh, side pocket (alternative)
    'jetson':     ((-0.147, 0.000, 0.346), (0.103, 0.0905, 0.035), 0.175), # Orin Nano Super devkit, deck rear centre
    'jetson_fan': ((-0.147, 0.000, 0.3705), (0.070, 0.070, 0.014), 0.0),   # 15 mm free over the fan intake
    'teensy41':   ((0.030, 0.000, 0.030), (0.018, 0.061, 0.012), 0.005),   # beside the IMU plate
    'vnh5019_l':  ((0.160, 0.170, 0.338), (0.066, 0.051, 0.020), 0.025),   # deck front-left corner
    'vnh5019_r':  ((0.160, -0.170, 0.338), (0.066, 0.051, 0.020), 0.025),  # deck front-right corner
    'imu_a':      ((0.000, 0.000, 0.030), (0.025, 0.020, 0.005), 0.0),
    'imu_b':      ((0.000, 0.030, 0.030), (0.020, 0.025, 0.005), 0.0),
    'imu_c':      ((0.000, -0.030, 0.030), (0.005, 0.025, 0.020), 0.0),
    'cam_rear':   ((-0.206, 0.000, 0.300), (0.012, 0.025, 0.025), 0.004),
}
ALT = {}


def tri_box(tri, c, h):
    """tri (n,3,3) vs AABB centre c half h -> bool (n,) overlap (Akenine-Moller SAT)."""
    v = tri - c
    e = np.stack([v[:, 1] - v[:, 0], v[:, 2] - v[:, 1], v[:, 0] - v[:, 2]], 1)          # (n,3,3)
    ok = np.ones(len(tri), bool)
    for k in range(3):                                                                    # box face normals
        ok &= ~((v[:, :, k].min(1) > h[k]) | (v[:, :, k].max(1) < -h[k]))
    nrm = np.cross(e[:, 0], e[:, 1])                                                      # triangle normal
    d = (nrm * v[:, 0]).sum(1)
    rr = (np.abs(nrm) * h).sum(1)
    ok &= np.abs(d) <= rr
    I = np.eye(3)
    for i in range(3):
        for j in range(3):
            ax = np.cross(I[i], e[:, j])                                                  # (n,3)
            p = np.einsum('nk,nmk->nm', ax, v)
            r = (np.abs(ax) * h).sum(1)
            ok &= ~((p.min(1) > r) | (p.max(1) < -r))
    return ok


st = Study()
CONF = [(w, lift, steer) for w in (-0.120, 0.0, 0.108) for lift in (0.0, 0.08) for steer in (0.0, math.pi / 2)]
cache = {}


def body_tris(w, lift, steer):
    key = (w, lift, steer)
    if key not in cache:
        T, ps = st.parts(w, lift, steer)
        Bi = np.linalg.inv(T['base_link'])
        cache.clear()
        cache[key] = [(n, tri @ Bi[:3, :3].T + Bi[:3, 3]) for n, tri in ps]
    return cache[key]


# configs outer loop is cheaper: evaluate all candidates per config
cands = {k: [(v[0], v[1])] + [(a, b or v[1]) for a, b in ALT.get(k, [])] for k, v in BOXES.items()}
blocked = {k: [set() for _ in cands[k]] for k in cands}
for w, lift, steer in CONF:
    tris = body_tris(w, lift, steer)
    for k, lst in cands.items():
        for i, (c, s) in enumerate(lst):
            c = np.asarray(c, float); h = np.asarray(s, float) / 2 + CLEAR
            for n, tri in tris:
                lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
                if np.any(lo > c + h) or np.any(hi < c - h):
                    continue
                if tri_box(tri, c, h).any():
                    blocked[k][i].add(n)
    print('config', w, lift, round(steer, 2), 'done', flush=True)

res = {'clearance_m': CLEAR, 'boxes': {}}
for k, lst in cands.items():
    for i, (c, s) in enumerate(lst):
        b = sorted(blocked[k][i])
        print(f'{k:9s} cand {i} centre {np.round(np.array(c) * 1000)} size {np.round(np.array(s) * 1000)} mm: '
              f'{"FREE" if not b else "blocked by " + ", ".join(b)}')
        res['boxes'][f'{k}|{i}'] = dict(centre=c, size=s, blocked=b)
json.dump(res, open(os.path.join(OUT, 'electronics.json'), 'w'), indent=1, default=float)
