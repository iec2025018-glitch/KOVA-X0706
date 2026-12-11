#!/usr/bin/env python3
"""Width-belt calibration: commanded track-width offset vs the measured track -> scale, offset, backlash.
Procedure: docs/CALIBRATION.md section 6.

  run   --session S [--values -0.09:0.09:0.03] [--mode rods|tape] [--cmd-topic /track_width_offset]
        sweeps the commanded width UP through the values, then DOWN (backlash = up/down difference).
        rods: two vertical rods (20 mm) clamped to the left / right arm modules cross the lidar plane; the lidar
              measures their separation at every step.   tape: you type the measured track (mm) at every step.
  solve --session S [--rod-separation-at-zero D | --anchor "cmd track_m"] [--hw-scale 80000 --hw-offset 0]
        fit:  measured = a + 2 s cmd - b dir   (both arms; dir +1 = approached from below)
        s = belt scale (true arm travel per commanded), b = backlash (arm travel), offset o from the anchor.
Output width.yaml -> calib_merge.py -> hardware.yaml width scale / offset (scale_new = scale_old / s,
offset_new = s * offset_old + o).
"""
import argparse
import math
import os

import numpy as np

from masqiller_calibration import results
from masqiller_calibration.lidar import mean_scan, to_xy
from masqiller_calibration.rosio import JS_NAMES, WIDTH, Session, js_arrays, scans_to_arrays

HOME_TRACK = 2 * 0.238
ROD_R = 0.010


def values(spec):
    lo, hi, st = (float(v) for v in spec.split(':'))
    up = list(np.round(np.arange(lo, hi + 1e-9, st), 4))
    return up + up[-2::-1]


def run(a):
    from masqiller_calibration.rosio import CalibNode
    from std_msgs.msg import Float64
    s = Session(a.session)
    node = CalibNode('calib_width', sim_time=a.sim_time or None, imu_topics={}, scan_topic=a.scan_topic if a.mode == 'rods' else None)
    pub = node.node.create_publisher(Float64, a.cmd_topic, 10)
    node.wait_for(['js'] + (['scan'] if a.mode == 'rods' else []))
    vals = values(a.values)
    # start below the first value so the first point is also approached from below
    pub.publish(Float64(data=float(vals[0] - 0.02))); node.spin_for(abs(vals[0] - 0.02) / 0.05 + a.settle)
    prev = vals[0] - 0.02
    for i, c in enumerate(vals):
        for _k in range(3):
            pub.publish(Float64(data=float(c))); node.spin_for(0.1)
        node.spin_for(abs(c - prev) / a.rate + a.settle)
        direction = 1 if c > prev else -1; prev = c
        rec = node.record(a.duration)
        arr = js_arrays(rec.get('js', []))
        meta = dict(cmd=float(c), dir=direction, mode=a.mode)
        if a.mode == 'rods':
            arr.update(scans_to_arrays(rec.get('scan', [])))
        else:
            v = input(f'cmd {c:+.3f} m: measured track (wheel centre to wheel centre) [mm]: ')
            meta['tape_track_m'] = float(v) / 1000.0
        s.save(f'width_{i:02d}', arr, meta)
        print(f'step {i}: cmd {c:+.4f} ({"up" if direction > 0 else "down"})', flush=True)
    pub.publish(Float64(data=0.0)); node.spin_for(3.0)


def rod_centres(arr):
    meta = arr['scan_meta']; m = mean_scan(arr['scan_r'], meta)
    P, ang, rng = to_xy(m, meta)
    out = {}
    for side, b in (('left', math.pi / 2), ('right', -math.pi / 2)):
        da = np.abs((ang - b + math.pi) % (2 * math.pi) - math.pi)
        sel = (da < math.radians(35)) & (rng < 0.75)
        if sel.sum() < 3:
            out[side] = None; continue
        Q = P[sel]; rq = rng[sel]
        # the rod is the nearest compact cluster.  Its returns cover the visible half circle about evenly in the lateral
        # coordinate, so their centroid lies pi/4 ROD_R in front of the axis (not ROD_R: that put each rod 0.21 ROD_R
        # too far out, +2 mm on the belt offset).  Range noise (~1 cm per return) is far above the 1 cm arc depth, so a
        # circle fit is noise-dominated; the centroid is the robust estimate.
        near = Q[rq < rq.min() + 0.03]
        c = near.mean(0); c = c + (math.pi / 4) * ROD_R * c / np.linalg.norm(c)   # arc centroid -> axis
        out[side] = (c, len(near))
    return out


def solve(a):
    s = Session(a.session)
    rows = []
    for n in s.names('width_'):
        arr, m = s.load(n)
        p = np.nanmean(arr['js_p'], axis=0) if len(arr['js_p']) else np.full(len(JS_NAMES), np.nan)
        js_w = (p[JS_NAMES.index(WIDTH[0])], p[JS_NAMES.index(WIDTH[1])])
        if m['mode'] == 'rods':
            rc = rod_centres(arr)
            if rc['left'] is None or rc['right'] is None:
                print(f'{n}: rods not found'); continue
            meas = float(np.linalg.norm(rc['left'][0] - rc['right'][0]))
        else:
            meas = m['tape_track_m']
        rows.append((m['cmd'], m['dir'], meas, js_w[0], js_w[1]))
    R = np.array(rows)
    c, d, y = R[:, 0], R[:, 1], R[:, 2]
    A = np.stack([np.ones_like(c), c, d], 1)
    sol, res, *_ = np.linalg.lstsq(A, y, rcond=None)
    pred = A @ sol; rms = float(np.sqrt(np.mean((y - pred) ** 2)))
    cov = np.linalg.inv(A.T @ A) * rms ** 2 * len(y) / max(len(y) - 3, 1)
    alpha, beta, gamma = sol
    scale = beta / 2; backlash = -gamma
    if a.anchor:
        ca, ta = (float(v) for v in a.anchor.split())
        # measured track at command ca approached from below: ta = home + 2 (s ca + o) - b
        offset = (ta - HOME_TRACK + backlash) / 2 - scale * ca
        anchor = f'tape {ta:.4f} m at cmd {ca:+.4f}'
    elif a.rod_separation_at_zero:
        offset = (alpha - a.rod_separation_at_zero) / 2
        anchor = f'rod separation {a.rod_separation_at_zero:.4f} m at true width 0'
    else:
        offset = float('nan'); anchor = 'none (offset unknown: give --anchor or --rod-separation-at-zero)'
    sig = np.sqrt(np.diag(cov))
    out = dict(tool='width', scale=scale, offset=offset, backlash=backlash, sigma_scale=sig[1] / 2, sigma_backlash=sig[2],
               fit_rms_m=rms, points=len(y), anchor=anchor, rows=[list(map(float, r)) for r in R],
               hardware=dict(scale_new=a.hw_scale / scale, offset_new=scale * a.hw_offset + (offset if math.isfinite(offset) else 0.0),
                             scale_old=a.hw_scale, offset_old=a.hw_offset))
    path = a.out or os.path.join(s.path, 'width.yaml')
    results.write(path, out, 'calib_width.py solve')
    print(f'width belt: scale {scale:.4f} (+-{sig[1] / 2:.4f}), offset {offset * 1000:+.2f} mm ({anchor}), backlash {backlash * 1000:.2f} mm '
          f'(+-{sig[2] * 1000:.2f}); fit rms {rms * 1000:.2f} mm over {len(y)} points -> {path}')
    print(f'hardware.yaml width: scale {a.hw_scale} -> {a.hw_scale / scale:.1f}, offset {a.hw_offset} -> {out["hardware"]["offset_new"]:.5f}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['run', 'solve'])
    ap.add_argument('--session', required=True)
    ap.add_argument('--values', default='-0.09:0.09:0.03')
    ap.add_argument('--mode', default='rods', choices=['rods', 'tape'])
    ap.add_argument('--cmd-topic', default='/track_width_offset')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--rate', type=float, default=0.05, help='belt speed m/s (wait time)')
    ap.add_argument('--settle', type=float, default=3.0)
    ap.add_argument('--duration', type=float, default=3.0)
    ap.add_argument('--rod-separation-at-zero', type=float, default=None)
    ap.add_argument('--anchor', default='')
    ap.add_argument('--hw-scale', type=float, default=80000.0)
    ap.add_argument('--hw-offset', type=float, default=0.0)
    ap.add_argument('--out', default='')
    ap.add_argument('--sim-time', action='store_true')
    a = ap.parse_args()
    {'run': run, 'solve': solve}[a.cmd](a)


if __name__ == '__main__':
    main()
