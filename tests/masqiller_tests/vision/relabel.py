#!/usr/bin/env python3
"""Recompute the ground-truth labels of captured frames from the saved depth (colour pixel grid) + robot pose with
the given camera extrinsics (default: sensor_mount v2), and update each frame's json. Idempotent.
  python3 relabel.py [--cam "0.214974 0.506315 0.523599"]
"""
import argparse
import json
import pathlib

import cv2
import numpy as np

from capture import make_labels
from plan_locations import LabelMap

FR = pathlib.Path(__file__).resolve().parent / 'dataset' / 'frames'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cam', default='0.214974 0.506315 0.523599')
    a = ap.parse_args()
    x, z, pitch = (float(v) for v in a.cam.split())
    L = LabelMap()
    hs = []
    for mp in sorted(FR.glob('[0-9][0-9][0-9][0-9].json')):
        m = json.load(open(mp))
        fid = m['frame']
        d = cv2.imread(str(FR / f'{fid}_depth.png'), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000
        d[d == 0] = np.nan
        K = m['K']
        lab, hag, _ = make_labels(L, d.shape, d, K, K, np.array(m['R_world_base']), np.array(m['p_world_base']),
                                  [x, 0.0, z], pitch)
        cv2.imwrite(str(FR / f'{fid}_label.png'), lab)
        ok = lab < 255
        m.update(cam_t=[x, 0.0, z], cam_pitch=pitch, labelled_fraction=float(ok.mean()),
                 median_height_above_ground=float(np.median(hag[ok])) if ok.any() else float('nan'),
                 class_pixels=np.bincount(lab[ok].ravel(), minlength=8).tolist(), relabelled=True)
        json.dump(m, open(mp, 'w'), indent=1)
        hs.append(m['median_height_above_ground'])
    print(f'{len(hs)} frames relabelled, median height above ground: median {np.nanmedian(hs):+.3f} m, '
          f'p10 {np.nanpercentile(hs, 10):+.3f}, p90 {np.nanpercentile(hs, 90):+.3f}')


if __name__ == '__main__':
    main()
