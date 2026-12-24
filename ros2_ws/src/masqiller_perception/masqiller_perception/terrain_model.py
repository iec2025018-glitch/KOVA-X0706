"""Terrain patch classifier: features.py + a cv2.ml RTrees model -> per-patch class probabilities and a base-frame
ground grid. No ROS imports here (used by the node, the benchmark and the tests)."""
import json
import pathlib

import cv2
import numpy as np
import yaml

from . import features as F


def load_classes(classes_file, grip_presets_file=None, mu_source='preset'):
    """Class table: names, colours, no_go flags and the mu per class (from the grip presets if readable)."""
    cl = yaml.safe_load(open(classes_file))['classes']
    presets = {}
    if grip_presets_file and pathlib.Path(grip_presets_file).exists():
        presets = yaml.safe_load(open(grip_presets_file)).get('presets', {})
    mu = []
    for c in cl:
        if mu_source == 'sim':
            mu.append(float(c['mu_sim']))
        elif c['preset'] in presets:
            mu.append(float(presets[c['preset']]['mu']))
        else:
            mu.append(float(c['mu_preset']))
    return dict(names=[c['name'] for c in cl], presets=[c['preset'] for c in cl], mu=np.array(mu, np.float32),
                colours=np.array([c['colour'] for c in cl], np.uint8),
                no_go=np.array([bool(c.get('no_go', False)) for c in cl]))


class TerrainClassifier:
    def __init__(self, model_file, meta_file, use_depth=False, max_range=6.0):
        self.meta = json.load(open(meta_file))
        self.scale = float(self.meta['scale'])
        self.P = int(round(self.meta['patch_full_px'] * self.scale))
        self.full_p = int(self.meta['patch_full_px'])
        self.nc = len(self.meta['names'])
        self.use_depth = use_depth
        self.max_range = max_range
        self.mlp = None
        if str(model_file).endswith('.npz'):                 # camfix MLP (numpy weights, optional 3x3 context)
            d = np.load(str(model_file))
            self.mlp = dict(mu=d['mu'].astype(np.float32), sd=d['sd'].astype(np.float32), ctx=bool(d['ctx']),
                            depth=bool(d['depth']),
                            W=[d[f'W{i}'].astype(np.float32) for i in range(3)], b=[d[f'b{i}'].astype(np.float32) for i in range(3)])
            self.model = None
        else:
            self.model = cv2.ml.RTrees_load(str(model_file))
        self._geom_key = None

    def _geometry(self, shape, K, R_bc, t_bc):
        key = (shape, tuple(np.round(K, 3)), tuple(np.round(np.ravel(R_bc), 4)), tuple(np.round(t_bc, 4)))
        if key != self._geom_key:
            r0 = F.first_ground_row(shape, self.full_p, K, R_bc, t_bc, self.max_range)
            r0s = int(round(r0 * self.scale))
            sh = (int(round(shape[0] * self.scale)), int(round(shape[1] * self.scale)))
            Ks = tuple(k * self.scale for k in K)
            rng, xy = F.ground_range_grid(sh, self.P, r0s, Ks, R_bc, t_bc, self.max_range)
            self._g = dict(r0=r0, r0s=r0s, Ks=Ks, rng=rng, xy=xy, log_range=np.log(np.nan_to_num(rng, nan=self.max_range)),
                           valid=np.isfinite(rng), shape_s=sh)
            self._geom_key = key
        return self._g

    def process(self, rgb, K, R_bc, t_bc, depth=None):
        """rgb uint8 RGB (H, W, 3); K (fx, fy, cx, cy); R_bc / t_bc: camera optical frame -> base frame;
        depth: float32 metres in the colour pixel grid (only with use_depth)."""
        g = self._geometry(rgb.shape[:2], K, R_bc, t_bc)
        img = cv2.resize(rgb, (g['shape_s'][1], g['shape_s'][0]), interpolation=cv2.INTER_AREA) if self.scale != 1 else rgb
        dep = None
        if self.use_depth and depth is not None:
            dep = cv2.resize(depth, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
        X = F.patch_features(img, self.P, g['r0s'], g['log_range'], dep, g['Ks'], R_bc)
        R, C = X.shape[:2]
        valid = g['valid'][:R, :C]
        probs = np.zeros((R, C, self.nc), np.float32)
        if valid.any() and self.mlp is not None:
            m = self.mlp
            Xg = X[..., :42 if m['depth'] else 39]
            if m['ctx']:
                Xg = np.concatenate([Xg, self.context(Xg)], -1)
            h = (Xg[valid] - m['mu']) / m['sd']
            h = np.maximum(h @ m['W'][0] + m['b'][0], 0)
            h = np.maximum(h @ m['W'][1] + m['b'][1], 0)
            z = h @ m['W'][2] + m['b'][2]
            z = np.exp(z - z.max(1, keepdims=True))
            probs[valid] = z / z.sum(1, keepdims=True)
        elif valid.any():
            v = self.model.getVotes(X[valid].astype(np.float32), 0)
            labels = v[0].astype(int)
            p = np.zeros((v.shape[0] - 1, self.nc), np.float32)
            p[:, labels] = v[1:]
            probs[valid] = p / np.maximum(p.sum(1, keepdims=True), 1)
        return dict(probs=probs, valid=valid, r0=g['r0'], r0s=g['r0s'], full_p=self.full_p, rng=g['rng'][:R, :C],
                    xy=g['xy'][:R, :C], X=X, Ks=g['Ks'], shape_s=g['shape_s'])

    @staticmethod
    def context(X):
        """3x3 neighbourhood mean of the patch features (edge cells: mean over the neighbours that exist)"""
        R, C = X.shape[:2]
        k = np.ones((3, 3), np.float32)
        cnt = cv2.filter2D(np.ones((R, C), np.float32), -1, k, borderType=cv2.BORDER_CONSTANT)
        out = np.stack([cv2.filter2D(X[..., i].astype(np.float32), -1, k, borderType=cv2.BORDER_CONSTANT)
                        for i in range(X.shape[-1])], -1)
        return out / cnt[..., None]

    @staticmethod
    def grid_lookup(res, shape, K, R_bc, t_bc, xs, ys):
        """Class probabilities of base-frame ground cells (centres xs x ys, z = 0) by projecting each cell centre
        into the image and taking the patch it falls in. Returns (len(xs), len(ys), nc) and a known mask."""
        fx, fy, cx, cy = K
        X, Y = np.meshgrid(xs, ys, indexing='ij')
        pb = np.stack([X, Y, np.zeros_like(X)], -1) - np.asarray(t_bc)
        pc = pb @ np.asarray(R_bc)                                   # base -> optical: R_bc^T p
        z = pc[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = fx * pc[..., 0] / z + cx
            v = fy * pc[..., 1] / z + cy
        P = res['full_p']
        R, C, nc = res['probs'].shape
        i = np.floor((v - res['r0']) / P)
        j = np.floor(u / P)
        ok = (z > 0.1) & (i >= 0) & (i < R) & (j >= 0) & (j < C)
        ii, jj = np.where(ok, i, 0).astype(int), np.where(ok, j, 0).astype(int)
        ok &= res['valid'][ii, jj]
        out = np.where(ok[..., None], res['probs'][ii, jj], 0)
        return out, ok
