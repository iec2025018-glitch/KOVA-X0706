#!/usr/bin/env python3
"""Exact visual surface-class map of the Yosemite near ground (central 400 x 400 m).

The near-ground visual meshes (models/yosemite_real/yosemite_terrain/meshes/near_<si>_<sj>_<class>_<var>.obj) give
each 0.5 m lattice TRIANGLE one surface class (decided at its centroid from a blurred class field + noise, see
fetch_yosemite_terrain.build_near_ground). The 1 m classes.u8 raster differs from what the camera sees by up to
~1-2 m at boundaries, so the ground truth is taken from the meshes themselves.

Output label_map.npz:
  tri0, tri1  uint8 [N-1, N-1]  class of the upper-left (a,c,b) / lower-right (b,c,d) triangle of each lattice cell
                                (255 = no near mesh)
  z           float32 [N, N]    lattice post height (world z, m)
  x0, y0, res                    post (0, 0) world xy (north-west corner), lattice spacing; rows go south
  river_depth float32 [N-1,N-1] river water depth above the bed (m) per cell (from river_depth_cm.u8, 1 m)
"""
import json
import pathlib
import re

import numpy as np

SH = pathlib.Path.home() / 'ros2_ws/src/swerve_sim_env/models/yosemite_real/yosemite_terrain'
NAMES = ['dry_meadow', 'wet_marsh', 'granite', 'sand_bank', 'forest_duff', 'dirt_trail', 'asphalt', 'riverbed']
OUT = pathlib.Path(__file__).resolve().parent / 'label_map.npz'
RES = 0.5


def read_obj(p):
    V, F = [], []
    for ln in open(p):
        if ln.startswith('v '):
            V.append(ln.split()[1:4])
        elif ln.startswith('f '):
            F.append([int(t.split('/')[0]) for t in ln.split()[1:4]])
    return np.array(V, float), np.array(F, np.int64) - 1


def main():
    files = sorted((SH / 'meshes').glob('near_*.obj'))
    rx = re.compile(r'near_\d+_\d+_(.+)_(\d)\.obj')
    data = []
    xmin = ymax = None
    for f in files:
        nm = rx.match(f.name).group(1)
        V, F = read_obj(f)
        data.append((NAMES.index(nm), V, F))
        xmin = V[:, 0].min() if xmin is None else min(xmin, V[:, 0].min())
        ymax = V[:, 1].max() if ymax is None else max(ymax, V[:, 1].max())
    xmax = max(d[1][:, 0].max() for d in data)
    n = int(round((xmax - xmin) / RES)) + 1
    tri = np.full((2, n - 1, n - 1), 255, np.uint8)
    z = np.full((n, n), np.nan, np.float32)
    for c, V, F in data:
        cj = (V[:, 0] - xmin) / RES
        ci = (ymax - V[:, 1]) / RES
        vi, vj = np.round(ci).astype(int), np.round(cj).astype(int)
        z[vi, vj] = V[:, 2]
        g_i, g_j = ci[F].mean(1), cj[F].mean(1)
        i, j = np.floor(g_i).astype(int), np.floor(g_j).astype(int)
        half = ((g_i - i) + (g_j - j) > 1.0).astype(int)
        tri[half, i, j] = c
    # river depth (1 m posts; post (r, c) at X = ox + c, Y = oy - r)
    zm = json.loads((SH / 'zones/zones.json').read_text())
    W, H = zm['width'], zm['height']
    dep = np.fromfile(SH / 'zones/river_depth_cm.u8', np.uint8).reshape(H, W).astype(np.float32) / 100
    cx = xmin + (np.arange(n - 1) + 0.5) * RES
    cy = ymax - (np.arange(n - 1) + 0.5) * RES
    jj = np.clip(np.round((cx - zm['origin_x']) / zm['res']).astype(int), 0, W - 1)
    ii = np.clip(np.round((zm['origin_y'] - cy) / zm['res']).astype(int), 0, H - 1)
    rdep = dep[np.ix_(ii, jj)]
    np.savez_compressed(OUT, tri0=tri[0], tri1=tri[1], z=z, x0=xmin, y0=ymax, res=RES, river_depth=rdep,
                        names=np.array(NAMES))
    cnt = np.bincount(tri[tri < 255].ravel(), minlength=8)
    print(f'{len(files)} meshes, lattice {n}x{n}, x0 {xmin} y0 {ymax}, nan z {np.isnan(z).sum()}, unlabelled {np.sum(tri == 255)}')
    for k, nm in enumerate(NAMES):
        print(f'  {nm:12s} {cnt[k] / cnt.sum() * 100:5.1f} %')


if __name__ == '__main__':
    main()
