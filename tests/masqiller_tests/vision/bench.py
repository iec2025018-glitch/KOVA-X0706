#!/usr/bin/env python3
"""Single-core speed of the node's per-frame pipeline (features + RTrees + grid lookup) on dataset frames.

  taskset -c 3 python3 bench.py [--model rgb|rgbd] [--n 200]
"""
import argparse
import json
import pathlib
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path.home() / 'ros2_ws/src/masqiller_perception'))
from masqiller_perception.terrain_model import TerrainClassifier  # noqa: E402
from build_features import CAM_T, R_BC  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
MD = pathlib.Path.home() / 'ros2_ws/src/masqiller_perception/models'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='rgb')
    ap.add_argument('--n', type=int, default=200)
    a = ap.parse_args()
    cv2.setNumThreads(1)
    clf = TerrainClassifier(MD / f'terrain_rtrees_{a.model}.yml.gz', MD / 'terrain_model.json', use_depth=a.model == 'rgbd')
    fr = sorted((HERE / 'dataset/frames').glob('[0-9][0-9][0-9][0-9].json'))[:40]
    imgs = []
    for f in fr:
        m = json.load(open(f))
        rgb = cv2.cvtColor(cv2.imread(str(f.with_name(m['frame'] + '_rgb.jpg'))), cv2.COLOR_BGR2RGB)
        d = cv2.imread(str(f.with_name(m['frame'] + '_depth.png')), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000
        imgs.append((rgb, np.where(d > 0, d, np.nan).astype(np.float32), tuple(m['K'])))
    xs = np.arange(0.625, 3.0, 0.25)
    ys = np.arange(-0.875, 1.0, 0.25)
    t_f, cpu0 = [], time.process_time()
    w0 = time.perf_counter()
    for k in range(a.n):
        rgb, d, K = imgs[k % len(imgs)]
        t0 = time.perf_counter()
        res = clf.process(rgb, K, R_BC, CAM_T, d)
        TerrainClassifier.grid_lookup(res, rgb.shape, K, R_BC, CAM_T, xs, ys)
        t_f.append(time.perf_counter() - t0)
    wall = time.perf_counter() - w0
    t = np.array(t_f[5:]) * 1000
    print(json.dumps(dict(model=a.model, frames=a.n, ms_mean=round(t.mean(), 2), ms_p95=round(np.percentile(t, 95), 2),
                          fps_one_core=round(1000 / t.mean(), 1), cpu_per_wall=round((time.process_time() - cpu0) / wall, 2))))


if __name__ == '__main__':
    main()
