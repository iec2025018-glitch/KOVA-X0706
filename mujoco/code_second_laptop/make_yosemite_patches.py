#!/usr/bin/env python3
"""Cut 6 x 6 m terrain patches from the real Yosemite ground used by the Gazebo world (24 Dec 2026).

Source: ~/ros2_ws/src/swerve_sim_env/models/yosemite_real/yosemite_terrain/zones/ground_z.f32 (1 m USGS 3DEP lidar
DTM bed, 1200 x 1200 m around the site) and classes.u8 (surface class per metre). Like build_yosemite_core.py the
collision height is ground_z - sink[class]. The surface friction per patch is the Gazebo MATERIALS mu of the patch's
majority class.

Each patch: 6 x 6 m, resampled to 5 cm (121 x 121, bilinear on the 1 m grid; the DTM has no detail finer than 1 m,
rocks / steps are covered by the synthetic 'steps' task), rotated so the patch's mean uphill direction is +x, heights
relative to the patch centre. Classes 1 (wet marsh) and 7 (riverbed) are skipped (not drivable for this skill set).
Patches are picked to spread the mean grade 0-30 deg and the surface classes (roads/trails, meadow, banks, granite,
forest floor).

Output: mujoco/data/yosemite_patches.npz  (float16 heights; ~2.8 MB for 96 patches)
    python make_yosemite_patches.py [--n 96]
"""
import argparse
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/yosemite_real/yosemite_terrain/zones')
# Gazebo MATERIALS (fetch_yosemite_terrain.py): id name mu sink
MAT = {0: ('dry_meadow', 0.60, 0.004), 1: ('wet_marsh', 0.20, 0.025), 2: ('granite', 0.95, 0.0), 3: ('sand_bank', 0.45, 0.012),
       4: ('forest_duff', 0.35, 0.008), 5: ('dirt_trail', 0.55, 0.002), 6: ('asphalt', 0.85, 0.0), 7: ('riverbed', 0.30, 0.020)}
SIZE = 6.0; RES = 0.05; NP = int(round(SIZE / RES)) + 1


def bilinear(z, r, c):
    H, W = z.shape
    r = np.clip(r, 0, H - 1.001); c = np.clip(c, 0, W - 1.001)
    r0 = np.floor(r).astype(int); c0 = np.floor(c).astype(int); fr = r - r0; fc = c - c0
    return (z[r0, c0] * (1 - fr) * (1 - fc) + z[r0 + 1, c0] * fr * (1 - fc) + z[r0, c0 + 1] * (1 - fr) * fc
            + z[r0 + 1, c0 + 1] * fr * fc)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--n', type=int, default=96); ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args(); rng = np.random.default_rng(a.seed)
    zm = json.load(open(os.path.join(SRC, 'zones.json'))); H, W = zm['height'], zm['width']
    cls = np.fromfile(os.path.join(SRC, 'classes.u8'), np.uint8).reshape(H, W)
    zbed = np.fromfile(os.path.join(SRC, 'ground_z.f32'), '<f4').reshape(H, W).astype(np.float64)
    sink = np.array([MAT[k][2] for k in range(8)])
    z = zbed - sink[cls]
    # candidate centres on a 3 m lattice, away from the edge
    cand = []
    for i in range(10, H - 10, 3):
        for j in range(10, W - 10, 3):
            win = z[i - 3:i + 4, j - 3:j + 4]; cw = cls[i - 3:i + 4, j - 3:j + 4]
            if np.isin(cw, (1, 7)).mean() > 0.05: continue
            gy, gx = np.gradient(win)                 # per metre; rows go south (Y decreases with i)
            gxe, gye = gx.mean(), -gy.mean()           # east / north components of the gradient
            grade = math.degrees(math.atan(math.hypot(gxe, gye)))
            if grade > 32: continue
            rough = float(np.std(win - (win.mean() + gx.mean() * (np.arange(7)[None, :] - 3) + gy.mean() * (np.arange(7)[:, None] - 3))))
            vals, cnt = np.unique(cw, return_counts=True)
            cand.append((i, j, grade, math.atan2(gye, gxe), int(vals[cnt.argmax()]), rough))
    cand = np.array(cand)
    print('candidates', len(cand))
    bins = np.arange(0, 33, 4.0); per = int(math.ceil(a.n / (len(bins) - 1))); pick = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        idx = np.flatnonzero((cand[:, 2] >= lo) & (cand[:, 2] < hi))
        if not len(idx): continue
        # spread over classes: round-robin by class
        by = {}
        for k in rng.permutation(idx): by.setdefault(int(cand[k, 4]), []).append(k)
        got = []
        while len(got) < per and any(by.values()):
            for c_ in list(by):
                if by[c_] and len(got) < per: got.append(by[c_].pop())
        pick += got
    pick = pick[:a.n]
    u = (np.arange(NP) - (NP - 1) / 2) * RES                      # local metres, x forward (uphill), y left
    LX, LY = np.meshgrid(u, u, indexing='ij')                      # patch[ix, iy]
    P = []; meta = []
    for k in pick:
        i, j, grade, upang, c_, rough = cand[k]
        ca, sa = math.cos(upang), math.sin(upang)
        E = LX * ca - LY * sa; N_ = LX * sa + LY * ca              # east / north offsets (m)
        rr = i - N_ / zm['res']; cc = j + E / zm['res']
        h = bilinear(z, rr, cc); h = h - h[(NP - 1) // 2, (NP - 1) // 2]
        P.append(h.astype(np.float16))
        meta.append(dict(row=int(i), col=int(j), x=round(zm['origin_x'] + j * zm['res'], 1), y=round(zm['origin_y'] - i * zm['res'], 1),
                         grade_deg=round(float(grade), 2), uphill_deg=round(math.degrees(upang), 1), cls=MAT[int(c_)][0],
                         mu=MAT[int(c_)][1], rough_m=round(float(rough), 3)))
    P = np.stack(P)
    # grade along +x actually realised in the resampled patch (centre 3 m), for the curriculum
    gx = np.array([float(np.polyfit(u[40:81], p[40:81, 60].astype(float), 1)[0]) for p in P])
    os.makedirs(os.path.join(HERE, 'data'), exist_ok=True)
    out = os.path.join(HERE, 'data', 'yosemite_patches.npz')
    np.savez_compressed(out, h=P, res=RES, size=SIZE, grade_deg=np.array([m['grade_deg'] for m in meta]),
                        grade_x_deg=np.degrees(np.arctan(gx)), mu=np.array([m['mu'] for m in meta]),
                        cls=np.array([m['cls'] for m in meta]), meta=json.dumps(meta),
                        note='6x6 m Yosemite ground patches (ground_z - sink), 5 cm, uphill = +x, h relative to centre')
    print('wrote', out, os.path.getsize(out) // 1024, 'kB', P.shape)
    for m in meta[::8]: print(m)


if __name__ == '__main__':
    main()
