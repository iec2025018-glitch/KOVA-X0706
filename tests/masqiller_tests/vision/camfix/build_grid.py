#!/usr/bin/env python3
"""camfix: full patch-grid dataset from the Yosemite capture frames (vision/dataset/frames) -> data/grid_yos.npz

Per patch (node grid: scale 0.5, 16 px patches from the first ground row): the 42 features (features.py), the
terrain label (majority >= 70 % of >= 60 % labelled pixels, as build_features.py), an OBSTACLE ground truth (>= 50 %
of the patch's depth pixels > 0.6 m above the label-map ground, i.e. the trunks / crowns / boulders capture.py
ignores), the depth geometry of open_set.patch_geometry, the flat-ground range, (row, col) and the frame / split.
Train frames get one photometric copy (aug = 1), as build_features.py.
"""
import json
import pathlib
import sys

import cv2
import numpy as np

V = pathlib.Path.home() / 'swerve_metrics/masqiller_tests/vision'
sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
sys.path.insert(0, str(V))
from masqiller_perception import features as F  # noqa: E402
from masqiller_perception import open_set as O  # noqa: E402
from build_features import photometric  # noqa: E402
from capture import make_labels  # noqa: E402
from plan_locations import LabelMap  # noqa: E402

FR = V / 'dataset' / 'frames'
OUT = pathlib.Path(__file__).resolve().parent / 'data'
FULL_P, SCALE, MAX_RANGE = 32, 0.5, 6.0
GK = ('frac', 'nz', 'res', 'hmean', 'hspan', 'rng', 'planar', 'dxy')


def grid_frame(rgb, depth, K, R_bc, t_bc):
    """-> X (R, C, 42), geometry dict, flat range (R, C), r0 (full-res row), P"""
    P = int(FULL_P * SCALE)
    r0 = F.first_ground_row(rgb.shape, FULL_P, K, R_bc, t_bc, MAX_RANGE)
    img = cv2.resize(rgb, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
    dep = cv2.resize(depth, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
    Ks = tuple(k * SCALE for k in K)
    r0s = int(round(r0 * SCALE))
    rng, xy = F.ground_range_grid(img.shape, P, r0s, Ks, R_bc, t_bc, MAX_RANGE)
    X = F.patch_features(img, P, r0s, np.log(np.nan_to_num(rng, nan=MAX_RANGE)), dep, Ks, R_bc)
    g = O.patch_geometry(dep, P, Ks, R_bc, t_bc, r0s)
    R, C = X.shape[:2]
    g = {k: v[:R, :C] for k, v in g.items()}
    return X, g, rng[:R, :C], xy[:R, :C], r0


def depth_in_colour(dmm, K, Kd, shape):
    d = np.where(dmm > 0, dmm / 1000.0, np.nan).astype(np.float32)
    fx, fy, cx, cy = K
    fxd, fyd, cxd, cyd = Kd
    u = (np.arange(shape[1], dtype=np.float32) - cx) * fxd / fx + cxd
    v = (np.arange(shape[0], dtype=np.float32) - cy) * fyd / fy + cyd
    uu, vv = np.meshgrid(u.astype(np.float32), v.astype(np.float32))
    return cv2.remap(d, uu, vv, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=float('nan'))


def main():
    L = LabelMap()
    rs = np.random.default_rng(5)
    keys = ['X', 'y', 'obst', 'frame', 'split', 'aug', 'row', 'col', 'flat_rng', 'xy'] + \
        ['g_' + k for k in GK]
    out = {k: [] for k in keys}
    metas = sorted(FR.glob('[0-9][0-9][0-9][0-9].json'))
    for mp in metas:
        m = json.load(open(mp))
        fid = m['frame']
        rgb = cv2.cvtColor(cv2.imread(str(FR / f'{fid}_rgb.jpg')), cv2.COLOR_BGR2RGB)
        lab = cv2.imread(str(FR / f'{fid}_label.png'), cv2.IMREAD_UNCHANGED)
        dmm = cv2.imread(str(FR / f'{fid}_depth.png'), cv2.IMREAD_UNCHANGED).astype(np.float32)
        K = tuple(m['K'])
        depth = np.where(dmm > 0, dmm / 1000.0, np.nan).astype(np.float32)   # capture saved depth in the colour grid
        t_bc = np.array(m['cam_t'])
        R_bc = F.rot_y(m['cam_pitch']) @ F.optical_to_link()
        R_lv, t_lv = O.level_extrinsic(R_bc, t_bc, *O.roll_pitch_from_R(m['R_world_base']))
        _, hag, _ = make_labels(L, depth.shape, depth, K, K, np.array(m['R_world_base']), np.array(m['p_world_base']),
                                list(t_bc), m['cam_pitch'])
        ob_px = np.isfinite(hag) & (hag > 0.6)
        has = np.isfinite(depth) & (depth > 0.2) & (depth < 9.5)
        variants = [(rgb, 0)] + ([(photometric(rgb, rs), 1)] if m['split'] == 'train' else [])
        for img, ag in variants:
            X, g, frng, xy, r0 = grid_frame(img, depth, K, R_bc, t_bc)
            g = O.patch_geometry(cv2.resize(depth, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_NEAREST), 16, tuple(k * SCALE for k in K), R_lv, t_lv, int(round(r0 * SCALE)))
            g = {k: v[:X.shape[0], :X.shape[1]] for k, v in g.items()}
            R, C = X.shape[:2]
            blk = lambda a: a[r0:r0 + R * FULL_P, :C * FULL_P].reshape(R, FULL_P, C, FULL_P).transpose(0, 2, 1, 3).reshape(R, C, -1)  # noqa: E731
            lb, ob, hs = blk(lab), blk(ob_px), blk(has)
            y = np.full((R, C), 255, np.uint8)
            for i in range(R):
                for j in range(C):
                    v = lb[i, j]
                    mm = v < 255
                    if mm.mean() >= 0.6:
                        cnt = np.bincount(v[mm], minlength=8)
                        if cnt.max() / mm.sum() >= 0.7:
                            y[i, j] = cnt.argmax()
            obst = (ob.sum(-1) >= 0.5 * np.maximum(hs.sum(-1), 1)) & (hs.mean(-1) > 0.3)
            keep = np.ones((R, C), bool)
            rr, cc = np.mgrid[0:R, 0:C]
            out['X'].append(X[keep]); out['y'].append(y[keep]); out['obst'].append(obst[keep])
            out['frame'].append(np.full(keep.sum(), int(fid))); out['split'].append(np.full(keep.sum(), m['split'] == 'test'))
            out['aug'].append(np.full(keep.sum(), ag)); out['row'].append(rr[keep]); out['col'].append(cc[keep])
            out['flat_rng'].append(frng[keep]); out['xy'].append(xy[keep])
            for k in GK:
                out['g_' + k].append(g[k][keep])
    res = {k: np.concatenate(v) for k, v in out.items()}
    np.savez_compressed(OUT / 'grid_yos.npz', **res)
    y = res['y']
    print(len(metas), 'frames', len(y), 'patches; labelled', int((y < 255).sum()), 'obstacle', int(res['obst'].sum()))


if __name__ == '__main__':
    main()
