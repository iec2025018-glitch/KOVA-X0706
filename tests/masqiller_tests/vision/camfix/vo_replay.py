#!/usr/bin/env python3
"""camfix: offline replay of VisualOdomCore on a camfix recording (data/<tag>_frames g_/d_ PNGs, gyro + GT from
data/<tag>.jsonl), old (results/visual_odometry.py.pre_camfix) vs new (src). Same per-frame call as the node
(gyro rotation between processed frames from /imu/data, max_rate 10 Hz).

Metrics vs Gazebo ground truth: dead-reckoned planar path from the VO twists (gaps bridged by holding the last
accepted twist, like a consumer would, AND by GT-free zero-velocity, both reported), end-position error / distance
driven (drift per metre), per-frame body-speed error, |dv/dt| jumps, coverage, CPU per frame. Also the
'trusted' share (frames the new core marks usable for fusion) and the error on those only.

  python3 vo_replay.py <tag> [--old] [--param k=v ...]
"""
import argparse
import glob
import importlib.util
import json
import math
import os
import pathlib
import time

import cv2
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
NEW = pathlib.Path.home() / 'ros2_ws/src/masqiller_localization/scripts/visual_odometry.py'
OLD = pathlib.Path.home() / 'swerve_metrics/masqiller_tests/results/visual_odometry.py.pre_camfix'
cv2.setNumThreads(1)
NOGYRO = [False]


def load(path, name):
    from importlib.machinery import SourceFileLoader
    spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, str(path)))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def quat_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def run(tag, mod, params, quiet=False):
    fr = HERE / 'data' / f'{tag}_frames'
    ci = json.load(open(fr / 'camera_info.json'))
    K_c = np.array(ci['color']['k']).reshape(3, 3)
    K_d = np.array(ci['depth']['k']).reshape(3, 3)
    q = ci['T_bc']['q']
    T_bc = np.eye(4)
    T_bc[:3, :3] = quat_R(q[3], q[0], q[1], q[2])
    T_bc[:3, 3] = ci['T_bc']['t']
    gt, imu, drive = [], [], {}
    for ln in open(HERE / 'data' / f'{tag}.jsonl'):
        r = json.loads(ln)
        if r[0] == 'gt':
            gt.append(r[1:])
        elif r[0] == 'imu':
            imu.append(r[1:])
        elif r[0] == 'drive':
            drive[r[1]] = r[2]
    gt, imu = np.array(gt), np.array(imu)
    gyaw = np.array([math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) for w, x, y, z in gt[:, 4:8]])

    def gt_at(t):
        i = int(np.clip(np.searchsorted(gt[:, 0], t), 1, len(gt) - 1))
        return gt[i, 1], gt[i, 2], gyaw[i]

    def gt_twist(t, h=0.1):
        x0, y0, a0 = gt_at(t - h)
        x1, y1, a1 = gt_at(t + h)
        c, s = math.cos(a0), math.sin(a0)
        dx, dy = x1 - x0, y1 - y0
        return np.array([c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))]) / (2 * h)
    core = mod.VisualOdomCore(K_c, K_d, T_bc, **params)
    files = sorted(glob.glob(str(fr / 'g_*.png')), key=lambda f: float(os.path.basename(f)[2:-4]))
    t_start = drive.get('start', -1e9)
    files = [f for f in files if float(os.path.basename(f)[2:-4]) >= t_start - 1.0]
    period = 1.0 / params.get('max_rate', 10.0)
    t_last, prev_t = -1e9, None
    rows = []
    for f in files:
        t = float(os.path.basename(f)[2:-4])
        if t - t_last < period - 0.02:
            continue
        t_last = t
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        d = cv2.imread(f.replace('/g_', '/d_'), cv2.IMREAD_UNCHANGED).astype(np.float32) * 1e-3
        d[d == 0] = np.nan
        R = None
        if prev_t is not None and not NOGYRO[0]:
            sel = (imu[:, 0] > prev_t) & (imu[:, 0] <= t)
            if sel.sum() >= 2:
                R = np.eye(3)
                tp = prev_t
                for row in imu[sel]:
                    R = R @ cv2.Rodrigues(np.array(row[1:4]) * (row[0] - tp))[0]
                    tp = row[0]
        prev_t = t
        c0 = time.thread_time()
        out = core.process(t, gray, d, R)
        ms = (time.thread_time() - c0) * 1e3
        rows.append(dict(t=t, ok=bool(out['ok']), why=out.get('why'), v=out['twist'].tolist() if out['ok'] else None,
                         sig=np.sqrt(np.diag(out['twist_cov'])).tolist() if out['ok'] else None,
                         trusted=bool(out.get('trusted', out['ok'])), q=out.get('quality'), ms=ms,
                         gt=gt_twist(t).tolist(), inl=out.get('inliers'), n=out.get('tracked')))
    # dead reckoning (hold last accepted twist through gaps) vs GT
    x0, y0, a0 = gt_at(rows[0]['t'])

    def integrate(use, gap_gt=False):
        x, y, a = x0, y0, a0
        v = np.zeros(3)
        for i in range(1, len(rows)):
            dt = rows[i]['t'] - rows[i - 1]['t']
            if use(rows[i]):
                v = np.array(rows[i]['v'])
            elif gap_gt:
                v = np.array(rows[i]['gt'])          # gaps: perfect wheel+IMU stand-in -> error = VO's own share
            c, s = math.cos(a + 0.5 * v[2] * dt), math.sin(a + 0.5 * v[2] * dt)
            x += (c * v[0] - s * v[1]) * dt
            y += (s * v[0] + c * v[1]) * dt
            a += v[2] * dt
        return x, y, a
    xe, ye, _ = gt_at(rows[-1]['t'])
    pts = np.array([gt_at(r['t'])[:2] for r in rows])
    dist = float(np.hypot(*np.diff(pts, axis=0).T).sum())
    res = dict(tag=tag, frames=len(rows), dist_m=round(dist, 2))
    for name, use in (('all_ok', lambda r: r['ok']), ('trusted', lambda r: r['ok'] and r['trusted'])):
        x, y, _ = integrate(use)
        err = math.hypot(x - xe, y - ye)
        xg, yg, _ = integrate(use, True)
        err_g = math.hypot(xg - xe, yg - ye)
        sel = [r for r in rows if use(r)]
        if sel:
            e = np.array([np.hypot(r['v'][0] - r['gt'][0], r['v'][1] - r['gt'][1]) for r in sel])
            ez = np.array([abs(r['v'][2] - r['gt'][2]) for r in sel])
            vs = np.array([r['v'][:2] for r in sel])
            ts = np.array([r['t'] for r in sel])
            jumps = np.hypot(*np.diff(vs, axis=0).T) / np.maximum(np.diff(ts), 1e-3) if len(sel) > 1 else np.zeros(1)
            sig = np.array([math.hypot(r['sig'][0], r['sig'][1]) for r in sel])
            res[name] = dict(coverage=round(len(sel) / len(rows), 3), end_err_m=round(err, 3),
                             vo_share_end_err_m=round(err_g, 3), vo_share_drift_per_m=round(err_g / max(dist, 1e-6), 4),
                             drift_per_m=round(err / max(dist, 1e-6), 4), speed_err_mean=round(float(e.mean()), 4),
                             speed_err_p95=round(float(np.percentile(e, 95)), 4), wz_err_mean=round(float(ez.mean()), 4),
                             jumps_gt1p5=round(float(np.mean(jumps > 1.5)), 3),
                             nees_ratio=round(float(np.mean(e / np.maximum(sig, 1e-4))), 2))
        else:
            res[name] = dict(coverage=0.0)
    whys = {}
    for r in rows:
        if not r['ok']:
            whys[r['why']] = whys.get(r['why'], 0) + 1
    res['rejected'] = whys
    res['cpu_ms_mean'] = round(float(np.mean([r['ms'] for r in rows])), 2)
    res['cpu_ms_p95'] = round(float(np.percentile([r['ms'] for r in rows], 95)), 2)
    if not quiet:
        print(json.dumps(res, indent=1))
    return res, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--old', action='store_true')
    ap.add_argument('--param', nargs='*', default=[])
    ap.add_argument('--dump', default='')
    ap.add_argument('--nogyro', action='store_true')
    a = ap.parse_args()
    NOGYRO[0] = a.nogyro
    mod = load(OLD if a.old else NEW, 'vo_old' if a.old else 'vo_new')
    params = {}
    for kv in a.param:
        k, v = kv.split('=')
        params[k] = json.loads(v)
    res, rows = run(a.tag, mod, params)
    if a.dump:
        json.dump(rows, open(a.dump, 'w'))


if __name__ == '__main__':
    main()
