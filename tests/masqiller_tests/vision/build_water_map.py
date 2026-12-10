#!/usr/bin/env python3
"""Visible water surface of the Yosemite world (Merced river surface + pools/puddles) -> water_map.npz.

The water visuals (yosemite_water/meshes/river.obj, yosemite_effects/meshes/water_*.obj) do not follow the
riverbed class cells: river water spreads over marsh / duff cells near the banks and pools sit in the marsh. A
pixel is ground truth 'water' (class 7) when its depth point lies on this surface (capture.make_labels).
Raster: 0.25 m cells over the near box, value = highest water z in the cell (nan = no water).
"""
import pathlib

import cv2
import numpy as np

from build_label_map import read_obj

HERE = pathlib.Path(__file__).resolve().parent
M = pathlib.Path.home() / 'ros2_ws/src/swerve_sim_env/models/yosemite_real'
RES = 0.25
X0, Y0, SIZE = -199.5, 199.5, 400.0


def main():
    n = int(SIZE / RES)
    wz = np.full((n, n), -1e9, np.float32)
    files = [M / 'yosemite_water/meshes/river.obj'] + sorted((M / 'yosemite_effects/meshes').glob('water_*.obj'))
    nt = 0
    for f in files:
        V, F = read_obj(f)
        if len(F) == 0:
            continue
        T = V[F]                                              # (nf, 3, 3)
        cx, cy = T[..., 0].mean(1), T[..., 1].mean(1)
        keep = (cx > X0 - 2) & (cx < X0 + SIZE + 2) & (cy < Y0 + 2) & (cy > Y0 - SIZE - 2)
        T = T[keep]
        zt = T[..., 2].mean(1)
        pix = np.stack([(T[..., 0] - X0) / RES, (Y0 - T[..., 1]) / RES], -1)
        # fast path: rasterise each triangle into a mask with fillPoly in z-order on a scratch image of z values
        img = np.full((n, n), -1e9, np.float32)
        order = np.argsort(zt)
        for k in order:
            cv2.fillConvexPoly(img, np.round(pix[k] * 4).astype(np.int32), float(zt[k]), lineType=cv2.LINE_8, shift=2)
        wz = np.maximum(wz, img)
        nt += len(T)
        print(f'{f.name}: {len(T)} triangles in box')
    wz[wz < -1e8] = np.nan
    np.savez_compressed(HERE / 'water_map.npz', z=wz, x0=X0, y0=Y0, res=RES)
    print(f'water cells: {np.isfinite(wz).sum()} ({np.isfinite(wz).mean() * 100:.1f} % of the near box), {nt} triangles')


if __name__ == '__main__':
    main()
