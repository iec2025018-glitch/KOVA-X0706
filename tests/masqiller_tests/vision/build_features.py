#!/usr/bin/env python3
"""Patch features + labels from the captured frames -> dataset/features_s<scale>.npz

A patch is the footprint of 32 x 32 full-resolution pixels (16 x 16 at --scale 0.5). Its label is the majority
ground-truth class when >= 60 % of its pixels are labelled and >= 70 % of those agree; otherwise it is skipped.
Train frames also get --aug photometric copies (per-channel gain, gamma, exposure, sensor noise) so the
classifier does not lean on the sim's exact colours.
"""
import argparse
import json
import pathlib
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception import features as F  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
FR = HERE / 'dataset' / 'frames'
# default camera (sensor_mount v2); each frame's json carries the extrinsics it was labelled with
CAM_T = np.array([0.214974, 0.0, 0.506315])
CAM_PITCH = 0.523599
R_BC = F.rot_y(CAM_PITCH) @ F.optical_to_link()
FULL_P = 32
MAX_RANGE = 8.0


def photometric(rgb, rng):
    x = rgb.astype(np.float32) / 255.0
    x = x * rng.uniform(0.85, 1.15, 3)[None, None, :] * rng.uniform(0.7, 1.3)
    x = np.clip(x, 0, 1) ** rng.uniform(0.8, 1.25)
    x = x + rng.normal(0, rng.uniform(0.0, 0.02), x.shape)
    return np.clip(x * 255, 0, 255).astype(np.uint8)


def frame_patches(rgb, lab, depth, K, scale, use_depth=True, R_BC=R_BC, CAM_T=CAM_T):
    P = int(round(FULL_P * scale))
    r0 = F.first_ground_row(rgb.shape, FULL_P, K, R_BC, CAM_T, MAX_RANGE)
    if scale != 1.0:
        img = cv2.resize(rgb, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        dep = None if depth is None else cv2.resize(depth, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
    else:
        img, dep = rgb, depth
    Ks = tuple(k * scale for k in K)
    r0s = int(round(r0 * scale))
    rng, xy = F.ground_range_grid(img.shape, P, r0s, Ks, R_BC, CAM_T, MAX_RANGE)
    X = F.patch_features(img, P, r0s, np.log(np.nan_to_num(rng, nan=MAX_RANGE)), dep if use_depth else None, Ks, R_BC)
    # labels from the full-resolution label image (same patch footprint)
    R, C = X.shape[:2]
    lb = lab[r0:r0 + R * FULL_P, :C * FULL_P].reshape(R, FULL_P, C, FULL_P).transpose(0, 2, 1, 3).reshape(R, C, -1)
    y = np.full((R, C), 255, np.uint8)
    purity = np.zeros((R, C), np.float32)
    for i in range(R):
        for j in range(C):
            v = lb[i, j]
            m = v < 255
            if m.mean() < 0.6:
                continue
            cnt = np.bincount(v[m], minlength=8)
            c = int(cnt.argmax())
            purity[i, j] = cnt[c] / m.sum()
            if purity[i, j] >= 0.7:
                y[i, j] = c
    rows = np.repeat(np.arange(R)[:, None], C, 1)
    return X, y, rng, xy, rows, r0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scale', type=float, default=0.5)
    ap.add_argument('--aug', type=int, default=1)
    a = ap.parse_args()
    rs = np.random.default_rng(5)
    metas = sorted(FR.glob('[0-9][0-9][0-9][0-9].json'))
    out = {k: [] for k in ['X', 'y', 'frame', 'split', 'aug', 'range', 'xy', 'row', 'block']}
    for mp in metas:
        m = json.load(open(mp))
        fid = m['frame']
        rgb = cv2.cvtColor(cv2.imread(str(FR / f'{fid}_rgb.jpg')), cv2.COLOR_BGR2RGB)
        lab = cv2.imread(str(FR / f'{fid}_label.png'), cv2.IMREAD_UNCHANGED)
        dmm = cv2.imread(str(FR / f'{fid}_depth.png'), cv2.IMREAD_UNCHANGED).astype(np.float32)
        depth = np.where(dmm > 0, dmm / 1000.0, np.nan).astype(np.float32)
        K = tuple(m['K'])
        assert m.get('relabelled'), f'{fid}: run relabel.py first'
        cam_t = np.array(m['cam_t'])
        R_bc = F.rot_y(m['cam_pitch']) @ F.optical_to_link()
        variants = [(rgb, 0)] + ([(photometric(rgb, rs), k + 1) for k in range(a.aug)] if m['split'] == 'train' else [])
        for img, ag in variants:
            X, y, rng, xy, rows, r0 = frame_patches(img, lab, depth, K, a.scale, R_BC=R_bc, CAM_T=cam_t)
            keep = (y < 255) & np.isfinite(rng)
            n = int(keep.sum())
            out['X'].append(X[keep]); out['y'].append(y[keep]); out['range'].append(rng[keep]); out['xy'].append(xy[keep])
            out['row'].append(rows[keep])
            out['frame'].append(np.full(n, int(fid))); out['split'].append(np.full(n, m['split'] == 'test'))
            out['aug'].append(np.full(n, ag)); out['block'].append(np.full(n, m['block']))
    res = {k: np.concatenate(v) for k, v in out.items()}
    np.savez_compressed(HERE / 'dataset' / f'features_s{a.scale:g}.npz', **res, feature_names=np.array(F.FEATURE_NAMES + F.DEPTH_NAMES))
    y, te, ag = res['y'], res['split'], res['aug']
    print(f'{len(metas)} frames, {len(y)} patches ({(ag == 0).sum()} real), {res["X"].shape[1]} features')
    for c in range(8):
        print(f'  class {c}: train {np.sum((y == c) & ~te & (ag == 0)):6d}  test {np.sum((y == c) & te):6d}')


if __name__ == '__main__':
    main()
