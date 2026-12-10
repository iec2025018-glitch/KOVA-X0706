#!/usr/bin/env python3
"""Train + evaluate the terrain patch classifier (cv2.ml) with a split by LOCATION (40 m blocks).

  python3 train.py [--scale 0.5] [--save]     # --save writes the RTrees model + meta into masqiller_perception/models
Prints / writes dataset/eval_<tag>.json with per-class precision/recall, confusion matrices, mu errors, timings.
"""
import argparse
import json
import pathlib
import time

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
PKG = pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'
CLS = yaml.safe_load(open(PKG / 'config/terrain_classes.yaml'))['classes']
NAMES = [c['name'] for c in CLS]
MU = np.array([c['mu_preset'] for c in CLS], np.float32)
NC = len(NAMES)


def balance(y, cap, rng):
    idx = []
    for c in range(NC):
        k = np.flatnonzero(y == c)
        if len(k) > cap:
            k = rng.choice(k, cap, replace=False)
        idx.append(k)
    return np.concatenate(idx)


def train_rtrees(X, y, ntrees=100, depth=18, min_count=4):
    m = cv2.ml.RTrees_create()
    m.setMaxDepth(depth)
    m.setMinSampleCount(min_count)
    m.setActiveVarCount(0)
    m.setCalculateVarImportance(True)
    m.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, ntrees, 0))
    m.train(X.astype(np.float32), cv2.ml.ROW_SAMPLE, y.astype(np.int32))
    return m


def rtrees_proba(m, X):
    v = m.getVotes(X.astype(np.float32), 0)           # first row: class labels
    labels = v[0].astype(int)
    P = np.zeros((len(X), NC), np.float32)
    P[:, labels] = v[1:]
    return P / np.maximum(P.sum(1, keepdims=True), 1)


def train_svm(X, y, C=10.0, gamma=None):
    m = cv2.ml.SVM_create()
    m.setType(cv2.ml.SVM_C_SVC)
    m.setKernel(cv2.ml.SVM_RBF)
    m.setC(C)
    m.setGamma(gamma or 1.0 / X.shape[1])
    m.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER + cv2.TERM_CRITERIA_EPS, 20000, 1e-4))
    m.train(X.astype(np.float32), cv2.ml.ROW_SAMPLE, y.astype(np.int32))
    return m


def report(y, p, tag):
    cm = np.zeros((NC, NC), int)
    np.add.at(cm, (y, p), 1)
    prec = np.diag(cm) / np.maximum(cm.sum(0), 1)
    rec = np.diag(cm) / np.maximum(cm.sum(1), 1)
    f1 = 2 * prec * rec / np.maximum(prec + rec, 1e-9)
    present = cm.sum(1) > 0
    r = dict(tag=tag, accuracy=float(np.trace(cm) / cm.sum()), balanced_accuracy=float(rec[present].mean()),
             macro_f1=float(f1[present].mean()), precision=prec.round(3).tolist(), recall=rec.round(3).tolist(),
             f1=f1.round(3).tolist(), support=cm.sum(1).tolist(), confusion=cm.tolist())
    mu_t, mu_p = MU[y], MU[p]
    r['mu_mae_argmax'] = float(np.abs(mu_p - mu_t).mean())
    r['mu_over_0.1'] = float(np.mean(mu_p - mu_t > 0.1))       # dangerous: predicted grip >= 0.1 too high
    return r


def corridor_mu(d, te, P, tag):
    """Per test frame: mean true vs predicted (expected) mu over patches 0.5-2 m ahead, |y| < 0.4 m."""
    xy = d['xy']
    sel = te & (xy[:, 0] > 0.5) & (xy[:, 0] < 2.0) & (np.abs(xy[:, 1]) < 0.4)
    fr = d['frame'][sel]
    mu_t = MU[d['y'][sel]]
    mu_e = P[sel[te]] @ MU if P is not None else None
    errs = []
    for f in np.unique(fr):
        k = fr == f
        if k.sum() >= 3:
            errs.append(mu_e[k].mean() - mu_t[k].mean())
    e = np.array(errs)
    return dict(tag=tag, frames=len(e), mae=float(np.abs(e).mean()), bias=float(e.mean()),
                over_0p1=float(np.mean(e > 0.1)), p90_abs=float(np.percentile(np.abs(e), 90)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scale', type=float, default=0.5)
    ap.add_argument('--cap', type=int, default=6000)
    ap.add_argument('--save', action='store_true')
    ap.add_argument('--svm', action='store_true')
    ap.add_argument('--trees', type=int, default=100)
    ap.add_argument('--depth', type=int, default=18)
    ap.add_argument('--min-count', type=int, default=4)
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    d = dict(np.load(HERE / 'dataset' / f'features_s{a.scale:g}.npz'))
    X, y, te, ag = d['X'], d['y'].astype(int), d['split'].astype(bool), d['aug']
    nrgb = 39
    rng = np.random.default_rng(0)
    tr_idx = balance(np.where(~te, y, -1), a.cap * 2, rng)          # real + augmented train patches
    Xte, yte = X[te], y[te]
    results = {}
    for feat, cols in [('rgb', slice(0, nrgb)), ('rgbd', slice(0, X.shape[1]))]:
        Xtr, ytr = X[tr_idx][:, cols], y[tr_idx]
        t0 = time.time()
        rt = train_rtrees(Xtr, ytr, a.trees, a.depth, a.min_count)
        t_tr = time.time() - t0
        t0 = time.perf_counter()
        P = rtrees_proba(rt, Xte[:, cols])
        t_pr = (time.perf_counter() - t0) / len(Xte) * 1e6
        p = P.argmax(1)
        r = report(yte, p, f'rtrees_{feat}')
        r['mu_mae_expected'] = float(np.abs(P @ MU - MU[yte]).mean())
        r['corridor'] = corridor_mu(d, te, P, feat)
        r['train_s'], r['predict_us_per_patch'] = t_tr, t_pr
        r['n_train'] = int(len(ytr))
        imp = rt.getVarImportance().ravel()
        fn = list(d['feature_names'][cols])
        r['top_features'] = [(fn[i], round(float(imp[i]), 4)) for i in np.argsort(-imp)[:12]]
        results[r['tag']] = r
        print(f"{r['tag']:12s} acc {r['accuracy']:.3f} bal {r['balanced_accuracy']:.3f} F1 {r['macro_f1']:.3f} "
              f"muMAE {r['mu_mae_expected']:.3f} over {r['mu_over_0.1']:.3f} corridor MAE {r['corridor']['mae']:.3f} "
              f"({t_tr:.0f}s train, {t_pr:.1f} us/patch)", flush=True)
        if a.save and feat == 'rgb':
            best_rgb = rt
        if a.save and feat == 'rgbd':
            best_rgbd = rt
        if a.svm:
            mu_, sd_ = Xtr.mean(0), Xtr.std(0) + 1e-6
            sub = balance(ytr, 2500, rng)
            t0 = time.time()
            sv = train_svm((Xtr[sub] - mu_) / sd_, ytr[sub])
            t_tr = time.time() - t0
            t0 = time.perf_counter()
            ps = sv.predict(((Xte[:, cols] - mu_) / sd_).astype(np.float32))[1].ravel().astype(int)
            t_pr = (time.perf_counter() - t0) / len(Xte) * 1e6
            r = report(yte, ps, f'svm_{feat}')
            r['train_s'], r['predict_us_per_patch'] = t_tr, t_pr
            results[r['tag']] = r
            print(f"{r['tag']:12s} acc {r['accuracy']:.3f} bal {r['balanced_accuracy']:.3f} F1 {r['macro_f1']:.3f} "
                  f"({t_tr:.0f}s train, {t_pr:.1f} us/patch)", flush=True)
    for k, r in results.items():
        print(f'\n{k}: per class (precision / recall / support)')
        for c in range(NC):
            print(f'  {NAMES[c]:12s} {r["precision"][c]:.2f} / {r["recall"][c]:.2f} / {r["support"][c]}')
    json.dump(dict(scale=a.scale, names=NAMES, mu=MU.tolist(), results=results),
              open(HERE / 'dataset' / f'eval_s{a.scale:g}{a.tag}.json', 'w'), indent=1)
    if a.save:
        out = PKG / 'models'
        best_rgb.save(str(out / 'terrain_rtrees_rgb.yml.gz'))
        best_rgbd.save(str(out / 'terrain_rtrees_rgbd.yml.gz'))
        meta = dict(scale=a.scale, rtrees=dict(trees=a.trees, depth=a.depth, min_count=a.min_count), patch_full_px=32, n_rgb=nrgb, n_depth=X.shape[1] - nrgb, names=NAMES,
                    feature_names=list(d['feature_names']), trained_on='Yosemite sim (yosemite_core), D435i colour',
                    eval={k: dict(accuracy=v['accuracy'], macro_f1=v['macro_f1']) for k, v in results.items()})
        json.dump(meta, open(out / 'terrain_model.json', 'w'), indent=1)
        print('saved models to', out)


if __name__ == '__main__':
    main()
