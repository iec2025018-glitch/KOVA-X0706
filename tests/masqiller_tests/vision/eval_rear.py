#!/usr/bin/env python3
"""Transfer test: the front-camera (D435i) model on the REAR camera (IMX219, 112 deg, no depth).

Rear frames were saved by live_test.py at test-split poses, turned 180 deg. Ground truth per 32 px patch: 4 x 4
rays per patch are marched against the lidar terrain (label map heights) and looked up in the class map; a patch
is labelled when >= 70 % of its hits agree (no depth on this camera, so no vegetation/trunk masking: rays that
hit above-ground objects are labelled with the ground class behind them, a slight GT error).
"""
import json
import math
import pathlib
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception import features as F  # noqa: E402
from masqiller_perception.terrain_model import TerrainClassifier  # noqa: E402
from capture import rot_rpy  # noqa: E402
from plan_locations import LabelMap  # noqa: E402
from train import NAMES, MU, report  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
MD = pathlib.Path.home() / 'ros2_ws/src/masqiller_perception/models'
# base_footprint -> camera_rear_link (URDF: base_link +0.12, then -0.212 0 0.3, rpy 0 0.349066 pi); checked with TF
REAR_T = np.array([-0.212, 0.0, 0.42])
REAR_R = rot_rpy(0, 0.349066, math.pi) @ F.optical_to_link()        # optical -> base


def march(L, o, d, tmax=8.0, step=0.03):
    """First terrain hit of rays o + t d (world); returns xy (n, 2) or nan."""
    n = len(d)
    hit = np.full((n, 2), np.nan)
    alive = np.ones(n, bool)
    prev = np.zeros(n)
    for t in np.arange(step, tmax, step):
        p = o + d * t
        below = alive & (p[:, 2] < L.ground(p[:, 0], p[:, 1]))
        if below.any():
            lo, hi = prev[below], np.full(below.sum(), t)
            for _ in range(6):
                mid = (lo + hi) / 2
                q = o + d[below] * mid[:, None]
                b = q[:, 2] < L.ground(q[:, 0], q[:, 1])
                hi = np.where(b, mid, hi)
                lo = np.where(b, lo, mid)
            q = o + d[below] * hi[:, None]
            hit[below] = q[:, :2]
            alive &= ~below
        prev[:] = t
        if not alive.any():
            break
    return hit


def main():
    L = LabelMap()
    clf = TerrainClassifier(MD / 'terrain_rtrees_rgb.yml', MD / 'terrain_model.json', max_range=6.0)
    ys, ps = [], []
    for mp in sorted((HERE / 'dataset/rear').glob('*.json')):
        m = json.load(open(mp))
        rgb = cv2.cvtColor(cv2.imread(str(mp.with_name(mp.stem + '_rgb.jpg'))), cv2.COLOR_BGR2RGB)
        K = tuple(m['K'])
        res = clf.process(rgb, K, REAR_R, REAR_T)
        R, C = res['probs'].shape[:2]
        P = res['full_p']
        Rw, pw = np.array(m['R_world_base']), np.array(m['p_world_base'])
        o = pw + Rw @ REAR_T
        sub = (np.arange(4) + 0.5) * P / 4
        uu, vv = np.meshgrid(np.arange(C)[:, None] * P + sub[None, :], res['r0'] + np.arange(R)[:, None] * P + sub[None, :])
        # rays per (row, col, 4, 4)
        U = (np.arange(C) * P)[None, :, None, None] + sub[None, None, None, :] + 0 * sub[None, None, :, None]
        V = (res['r0'] + np.arange(R) * P)[:, None, None, None] + sub[None, None, :, None] + 0 * sub[None, None, None, :]
        U, V = np.broadcast_to(U, (R, C, 4, 4)), np.broadcast_to(V, (R, C, 4, 4))
        dopt = np.stack([(U - K[2]) / K[0], (V - K[3]) / K[1], np.ones_like(U)], -1).reshape(-1, 3)
        dw = dopt @ (Rw @ REAR_R).T
        dw /= np.linalg.norm(dw, axis=1, keepdims=True)
        xy = march(L, o, dw)
        c = np.where(np.isfinite(xy[:, 0]), L.cls(np.nan_to_num(xy[:, 0]), np.nan_to_num(xy[:, 1])), 255)
        c = np.where(np.isfinite(xy[:, 0]), c, 255).reshape(R, C, 16)
        for i in range(R):
            for j in range(C):
                if not res['valid'][i, j]:
                    continue
                v = c[i, j][c[i, j] < 255]
                if len(v) < 12:
                    continue
                cnt = np.bincount(v, minlength=8)
                if cnt.max() / len(v) >= 0.7:
                    ys.append(int(cnt.argmax()))
                    ps.append(int(res['probs'][i, j].argmax()))
    ys, ps = np.array(ys), np.array(ps)
    r = report(ys, ps, 'rear_transfer_rgb')
    print(f"rear frames {len(list((HERE / 'dataset/rear').glob('*.json')))}, patches {len(ys)}: acc {r['accuracy']:.3f} "
          f"bal {r['balanced_accuracy']:.3f} F1 {r['macro_f1']:.3f} muMAE {r['mu_mae_argmax']:.3f}")
    for k in range(len(NAMES)):
        print(f'  {NAMES[k]:12s} P {r["precision"][k]:.2f} R {r["recall"][k]:.2f} n {r["support"][k]}')
    json.dump(r, open(HERE / 'dataset' / 'eval_rear.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
