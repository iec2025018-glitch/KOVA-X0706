#!/usr/bin/env python3
"""Camera intrinsics (OpenCV): pinhole (plumb_bob) for the D435i colour camera, equidistant fisheye for the IMX219 160 deg
rear lens.  Procedure: docs/CALIBRATION.md section 2.

  capture --session S --name front --topic /camera/image_raw [--target chessboard:8x5:0.05] [--count 30]
          Move the board through the whole image (centre, corners, edges), tilted up to ~40 deg, near and far.
          A frame is kept when the board is found and its position / size / tilt differs from every kept frame.
          --pose-cmd CMD (sim): run CMD (with {i}) to place the board before each capture instead of waiting.
  solve   --session S --name front --model pinhole|fisheye [--out S/front_camera_info.yaml]
          writes a ROS camera_info YAML (camera_info_url for the driver) + reprojection error.
Target spec: chessboard:<inner x>x<inner y>:<square m>  or  charuco:<squares x>x<squares y>:<square m>:<marker m>:<DICT_...>
"""
import argparse
import glob
import os
import shlex
import subprocess

import cv2
import numpy as np

from masqiller_calibration import results
from masqiller_calibration.camera import Target, calibrate, camera_info_yaml
from masqiller_calibration.rosio import Session, image_to_np


def parse_target(s):
    p = s.split(':')
    nx, ny = (int(v) for v in p[1].split('x'))
    if p[0] == 'charuco':
        return Target('charuco', nx, ny, float(p[2]), float(p[3]), p[4] if len(p) > 4 else 'DICT_5X5_100')
    return Target('chessboard', nx, ny, float(p[2]))


def view_signature(c, shape):
    """board centre (normalised), size and a tilt proxy, to keep only different views."""
    c = c.reshape(-1, 2); h, w = shape[:2]
    ctr = c.mean(0) / [w, h]
    size = np.sqrt(cv2.contourArea(cv2.convexHull(c.astype(np.float32)))) / max(w, h)
    lo, hi = c.min(0), c.max(0)
    aspect = (hi[0] - lo[0]) / max(hi[1] - lo[1], 1)
    return np.array([ctr[0], ctr[1], size, 0.3 * np.log(max(aspect, 1e-3))])


def capture(a):
    from masqiller_calibration.rosio import CalibNode
    from sensor_msgs.msg import Image
    tgt = parse_target(a.target); s = Session(a.session); d = os.path.join(s.path, a.name); os.makedirs(d, exist_ok=True)
    node = CalibNode('calib_cam_intr', sim_time=a.sim_time or None, imu_topics={}, scan_topic=None, js_topic=None,
                     extra={'img': (Image, a.topic, lambda m: m)})
    node.wait_for(['img'], 60)
    sigs = []; kept = 0; i = 0; tries = 0
    while kept < a.count and tries < a.count * 6:
        tries += 1
        if a.pose_cmd:
            if i >= a.poses:
                break
            subprocess.run(shlex.split(a.pose_cmd.format(i=i)), check=False); i += 1
            node.latest.pop('img', None); node.spin_for(a.settle)
            node.latest.pop('img', None); node.wait_for(['img'], 30)
        else:
            node.latest.pop('img', None); node.spin_for(0.5); node.wait_for(['img'], 10)
        m = node.latest.get('img')
        if m is None:
            continue
        img = image_to_np(m)
        det = tgt.detect(img)
        if det is None:
            print(f'  view {i}: board not found', flush=True)
            continue
        sig = view_signature(det[0], img.shape)
        if sigs and min(np.linalg.norm(sig - q) for q in sigs) < a.min_move:
            continue
        sigs.append(sig); cv2.imwrite(os.path.join(d, f'img_{kept:03d}.png'), img); kept += 1
        print(f'  kept {kept}/{a.count} (board at {sig[0]:.2f},{sig[1]:.2f} size {sig[2]:.2f})', flush=True)
    print(f'{kept} views saved in {d}')


def solve(a):
    tgt = parse_target(a.target); s = Session(a.session); d = os.path.join(s.path, a.name)
    files = sorted(glob.glob(os.path.join(d, 'img_*.png')))
    views, size = [], None
    for f in files:
        img = cv2.imread(f); size = (img.shape[1], img.shape[0])
        det = tgt.detect(img)
        if det is not None:
            views.append(det)
    if len(views) < 6:
        raise SystemExit(f'only {len(views)} usable views, need >= 6')
    res = calibrate(views, size, a.model)
    # drop gross outliers (> 3 x median per-view error) once
    med = np.median(res['per_view_rms'])
    keep = [v for v, e in zip(views, res['per_view_rms']) if e < max(3 * med, 0.5)]
    if len(keep) < len(views) and len(keep) >= 6:
        res = calibrate(keep, size, a.model); views = keep
    K, D = res['K'], res['D']
    # parameter uncertainty by leave-one-out (jackknife over views)
    jk = []
    if len(views) >= 8:
        for k in range(len(views)):
            r = calibrate(views[:k] + views[k + 1:], size, a.model)
            jk.append([r['K'][0, 0], r['K'][1, 1], r['K'][0, 2], r['K'][1, 2]])
        jk = np.array(jk); sig = np.sqrt((len(jk) - 1) / len(jk) * ((jk - jk.mean(0)) ** 2).sum(0))
    else:
        sig = np.full(4, np.nan)
    print(f'{a.name}: {len(views)} views, model {a.model}, rms {res["rms"]:.3f} px')
    print(f'  fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}  (1 sigma {np.round(sig, 2)})')
    print(f'  D {np.round(D, 5)}')
    out = a.out or os.path.join(s.path, f'{a.name}_camera_info.yaml')
    ci = camera_info_yaml(a.camera_name or a.name, res)
    results.write(out, ci, f'calib_camera_intrinsics.py solve: {a.name}, {a.model}, {len(views)} views, rms {res["rms"]:.3f} px')
    summ = dict(tool='camera_intrinsics', name=a.name, model=a.model, views=len(views), rms_px=res['rms'],
                fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2], sigma_fx_fy_cx_cy=sig, D=D, camera_info=out)
    results.write(os.path.join(s.path, f'{a.name}_intrinsics.yaml'), summ)
    print('wrote', out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['capture', 'solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--name', required=True)
    ap.add_argument('--camera-name', default='')
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--target', default='chessboard:8x5:0.05')
    ap.add_argument('--count', type=int, default=30)
    ap.add_argument('--min-move', type=float, default=0.05)
    ap.add_argument('--pose-cmd', default='')
    ap.add_argument('--poses', type=int, default=40)
    ap.add_argument('--settle', type=float, default=1.0)
    ap.add_argument('--model', default='pinhole', choices=['pinhole', 'fisheye'])
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    {'capture': capture, 'solve': solve}[a.cmd](a)


if __name__ == '__main__':
    main()
