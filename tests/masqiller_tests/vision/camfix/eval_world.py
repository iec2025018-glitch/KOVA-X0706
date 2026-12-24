#!/usr/bin/env python3
"""camfix: per-patch ground truth for a recorded drive in a flat-floor world (flaws demo, maze) and the labels the
terrain pipeline gives there, old (closed-set RTrees, what the demo showed) vs new (open-set: obstacle + unknown).

GT per patch, from the depth + Gazebo pose: OBSTACLE when >= 50 % of its depth points lie > 0.03 m above the floor
(z = 0) outside the visual-only grass strip; GRASS inside the strip (flaws: x 5.4..6.3, |y| < 0.75) when raised;
FLOOR otherwise. The floor is an untextured grey plane no terrain class describes: the right output is 'unknown'.

  python3 eval_world.py <tag> [--every 2] [--model rtrees|mlp:<npz>]
"""
import argparse
import glob
import json
import os
import pathlib
import sys

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
sys.path.insert(0, str(HERE))
from masqiller_perception import open_set as O  # noqa: E402
from masqiller_perception.terrain_model import TerrainClassifier  # noqa: E402
from build_grid import depth_in_colour  # noqa: E402

NAMES = ["dry_meadow", "wet_marsh", "granite", "sand_bank", "forest_duff", "dirt_trail", "asphalt", "riverbed"]
MODELS = pathlib.Path.home() / 'ros2_ws/src/masqiller_perception/models'


def quat_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load(tag):
    fr = HERE / 'data' / f'{tag}_frames'
    ci = json.load(open(fr / 'camera_info.json'))
    gt = []
    for ln in open(HERE / 'data' / f'{tag}.jsonl'):
        r = json.loads(ln)
        if r[0] == 'gt':
            gt.append(r[1:])
    files = sorted(glob.glob(str(fr / 'c_*.jpg')), key=lambda f: float(os.path.basename(f)[2:-4]))
    return fr, ci, np.array(gt), files


def gt_pose(gt, t):
    i = int(np.clip(np.searchsorted(gt[:, 0], t), 1, len(gt) - 1))
    r = gt[i] if abs(gt[i, 0] - t) < abs(gt[i - 1, 0] - t) else gt[i - 1]
    return quat_R(*r[4:8]), r[1:4], abs(r[0] - t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--every', type=int, default=2)
    ap.add_argument('--grass', default='5.4,6.3,0.75')
    a = ap.parse_args()
    fr, ci, gt, files = load(a.tag)
    K = tuple(np.array(ci['color']['k'])[[0, 4, 2, 5]])
    Kd = tuple(np.array(ci['depth']['k'])[[0, 4, 2, 5]])
    tb = ci['T_bc']
    q = tb['q']
    R_bc, t_bc = quat_R(q[3], q[0], q[1], q[2]), np.array(tb['t'])
    clf = TerrainClassifier(MODELS / 'terrain_rtrees_rgb.yml.gz', MODELS / 'terrain_model.json', False, 6.0)
    ood = O.OodModel(HERE / 'data' / 'ood_rgb.npz')
    gx0, gx1, gy = map(float, a.grass.split(','))
    # confusion: GT {floor, obstacle, grass} x predicted {8 classes, unknown, obstacle}
    gtn = ['floor', 'obstacle', 'grass']
    pn = NAMES + ['unknown', 'obstacle']
    cm_old = np.zeros((3, 8), int)
    cm_new = np.zeros((3, 10), int)
    corridor = []
    dump = []
    for f in files[::a.every]:
        t = float(os.path.basename(f)[2:-4])
        rgb = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2RGB)
        dmm = cv2.imread(f.replace('/c_', '/d_').replace('.jpg', '.png'), cv2.IMREAD_UNCHANGED).astype(np.float32)
        depth = depth_in_colour(dmm, K, Kd, rgb.shape[:2])
        Rw, pw, dtp = gt_pose(gt, t)
        if dtp > 0.05:
            continue
        res = clf.process(rgb, K, R_bc, t_bc)
        P, valid = res['probs'], res['valid']
        Rr, Cc = valid.shape
        S = clf.scale
        Ps = clf.P
        r0s = int(round(res['r0'] * S))
        dep_s = cv2.resize(depth, (int(rgb.shape[1] * S), int(rgb.shape[0] * S)), interpolation=cv2.INTER_NEAREST)
        Ks = tuple(k * S for k in K)
        R_lv, t_lv = O.level_extrinsic(R_bc, t_bc, *O.roll_pitch_from_R(Rw))
        g = O.patch_geometry(dep_s, Ps, Ks, R_lv, t_lv, r0s)
        g = {k: v[:Rr, :Cc] for k, v in g.items()}
        X = clf.last_X if hasattr(clf, 'last_X') else None
        # GT from depth at full res
        fx, fy, cx, cy = K
        v, u = np.mgrid[0:rgb.shape[0], 0:rgb.shape[1]].astype(np.float32)
        okd = np.isfinite(depth) & (depth > 0.15) & (depth < 6.0)
        D = np.where(okd, depth, 0)
        pc = np.stack([(u - cx) / fx * D, (v - cy) / fy * D, D], -1)
        pwld = (pc @ R_bc.T + t_bc) @ Rw.T + pw
        raised = okd & (pwld[..., 2] > 0.03)
        ingrass = (pwld[..., 0] > gx0) & (pwld[..., 0] < gx1) & (np.abs(pwld[..., 1]) < gy)
        FP = clf.full_p
        r0 = res['r0']
        blk = lambda m: m[r0:r0 + Rr * FP, :Cc * FP].reshape(Rr, FP, Cc, FP).mean((1, 3))  # noqa: E731
        fo, fg, fv = blk(raised & ~ingrass), blk(raised & ingrass), blk(okd)
        G = np.where(fo >= 0.5 * np.maximum(fv, 1e-6), 1, np.where(fg >= 0.3 * np.maximum(fv, 1e-6), 2, 0))
        G[fv < 0.3] = -1
        # new labels: obstacle > unknown > class
        img = cv2.resize(rgb, (dep_s.shape[1], dep_s.shape[0]), interpolation=cv2.INTER_AREA)
        from masqiller_perception import features as F
        Xf = F.patch_features(img, Ps, r0s, np.log(np.nan_to_num(res['rng'], nan=6.0)))[:Rr, :Cc]
        unk = ood.unknown(Xf.reshape(-1, Xf.shape[-1]), P.argmax(-1).ravel()).reshape(Rr, Cc)
        old = P.argmax(-1)
        veg = (~unk) & (old <= 1) & (P.max(-1) > 0.5)
        obst = O.obstacle_mask(g, veg=veg)
        new = np.where(obst, 9, np.where(unk, 8, old))
        m = valid & (G >= 0)
        np.add.at(cm_old, (G[m], old[m]), 1)
        np.add.at(cm_new, (G[m], new[m]), 1)
        dist = ood.distance(Xf.reshape(-1, Xf.shape[-1])).reshape(Rr, Cc)
        dump.append(dict(X=Xf[m], G=G[m], old=old[m], dist=dist[m], grad=Xf[..., ood.grad_col][m], flat=res['rng'][m],
                         **{k: g[k][m] for k in g}, t=np.full(m.sum(), t)))
    print(f'{a.tag}: {len(files[::a.every])} frames')
    for nm, cm, cols in (('OLD (closed-set RTrees rgb)', cm_old, NAMES), ('NEW (open-set)', cm_new, pn)):
        print(nm)
        print('  GT \\ pred   ' + ' '.join(f'{c[:8]:>8s}' for c in cols))
        for i in range(3):
            if cm[i].sum():
                print(f'  {gtn[i]:10s} ' + ' '.join(f'{x:8d}' for x in cm[i]) + f'   n={cm[i].sum()}')
    ok_floor_new = cm_new[0, 8] / max(cm_new[0].sum(), 1)
    ok_obst_new = cm_new[1, 9] / max(cm_new[1].sum(), 1)
    print(f'NEW: floor -> unknown {ok_floor_new:.3f}; obstacle -> obstacle {ok_obst_new:.3f}; '
          f'grass -> meadow/marsh {cm_new[2, :2].sum() / max(cm_new[2].sum(), 1):.3f}, -> obstacle {cm_new[2, 9] / max(cm_new[2].sum(), 1):.3f}')
    print(f'OLD: obstacle -> granite/dirt/sand/duff {cm_old[1, [2, 3, 4, 5]].sum() / max(cm_old[1].sum(), 1):.3f}; '
          f'grass -> meadow/marsh {cm_old[2, :2].sum() / max(cm_old[2].sum(), 1):.3f}')
    np.savez(HERE / 'data' / f'evalworld_{a.tag}.npz', **{k: np.concatenate([d_[k] for d_ in dump]) for k in dump[0]})
    json.dump(dict(tag=a.tag, cm_old=cm_old.tolist(), cm_new=cm_new.tolist(), pred_names=pn, gt_names=gtn),
              open(HERE / 'data' / f'evalworld_{a.tag}.json', 'w'))


if __name__ == '__main__':
    main()
