#!/usr/bin/env python3
"""Rubicon gate legs for the SlopeLatticePlanner unit test (12 Dec 2026, no sim, no ROS).

Writes the gradient field the elevation mapper would produce (0.05 m cells, central-difference gradient, 7 x 7 median
= slope_window 7) from the world heightmap (rubicon_offline.py load / height_at), over x -18..-2, y -8..8, plus the gate
legs (START -> g1 -> ... -> g10), in the binary format of test_lattice_planner.cpp Lattice.RubiconOffline:
  int32 w h; float64 ox oy res; float32 gx[w*h]; float32 gy[w*h] (rows = y); int32 n; n x float64 (sx sy gx gy)
Then (default) runs the test binary on it:
  python3 rubicon_planner_offline.py [--out FILE] [--uphill 2.0] [--fallback 2.5] [--no-run]
       [--legs 'sx,sy:gx,gy;...'] [--params 'lattice_reach=4,sample_step=0.025,...'] [--overlay]
--legs replaces the gate chain (e.g. legs from the logged ground-truth positions of a gate run); --params is passed as
RUBICON_PARAMS (keys: see test_lattice_planner.cpp); --overlay = the live _planner overlay's search parameters
(reach 4, sample_step 0.025, uphill_weight 2, downhill_weight 1) instead of the PlannerParams defaults.
Rocks / stumps are separate meshes and are NOT in the heightmap (the sim costmap marks them).
"""
import argparse
import os
import struct
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rubicon_offline as ro  # noqa: E402

TEST = os.path.expanduser('~/ros2_ws/build/masqiller_slope_planner/test_lattice_planner')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/rubicon_grad.bin')
    ap.add_argument('--res', type=float, default=0.05)
    ap.add_argument('--uphill', default=None)
    ap.add_argument('--fallback', default=None)
    ap.add_argument('--no-run', action='store_true')
    ap.add_argument('--legs', default=None)
    ap.add_argument('--params', default=None)
    ap.add_argument('--overlay', action='store_true')
    a = ap.parse_args()
    H = ro.load()
    x0, x1, y0, y1 = -18.0, -2.0, -8.0, 8.0
    res = a.res
    w, h = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    xs = x0 + (np.arange(w) + 0.5) * res
    ys = y0 + (np.arange(h) + 0.5) * res
    Z = np.array([[ro.height_at(H, x, y) for x in xs] for y in ys])          # rows = y
    gx = np.full_like(Z, np.nan)
    gy = np.full_like(Z, np.nan)
    gx[:, 1:-1] = (Z[:, 2:] - Z[:, :-2]) / (2 * res)
    gy[1:-1, :] = (Z[2:, :] - Z[:-2, :]) / (2 * res)
    k = 3
    from numpy.lib.stride_tricks import sliding_window_view as swv
    mgx = np.full_like(gx, np.nan)
    mgy = np.full_like(gy, np.nan)
    mgx[k:-k, k:-k] = np.nanmedian(swv(gx, (7, 7)), axis=(-2, -1))
    mgy[k:-k, k:-k] = np.nanmedian(swv(gy, (7, 7)), axis=(-2, -1))
    S = np.degrees(np.arctan(np.hypot(mgx, mgy)))
    print(f'grid {w} x {h} @ {res} m: slope median {np.nanmedian(S):.1f}, p90 {np.nanpercentile(S, 90):.1f}, '
          f'max {np.nanmax(S):.1f} deg')
    legs = [(ro.START, ro.GOALS[0])] + list(zip(ro.GOALS[:-1], ro.GOALS[1:]))
    if a.legs:
        legs = [tuple(tuple(float(v) for v in pt.split(',')) for pt in leg.split(':'))
                for leg in a.legs.split(';') if leg.strip()]
    with open(a.out, 'wb') as f:
        f.write(struct.pack('<iiddd', w, h, x0, y0, res))
        f.write(mgx.astype('<f4').tobytes())
        f.write(mgy.astype('<f4').tobytes())
        f.write(struct.pack('<i', len(legs)))
        for (sx, sy), (gx_, gy_) in legs:
            f.write(struct.pack('<dddd', sx, sy, gx_, gy_))
    print('wrote', a.out)
    if a.no_run:
        return
    env = dict(os.environ, RUBICON_GRAD=a.out)
    if a.uphill:
        env['RUBICON_UPHILL'] = a.uphill
    if a.fallback:
        env['RUBICON_FALLBACK'] = a.fallback
    kv = []
    if a.overlay:
        kv.append('lattice_reach=4,sample_step=0.025,uphill_weight=2,downhill_weight=1')
    if a.params:
        kv.append(a.params)
    if kv:
        env['RUBICON_PARAMS'] = ','.join(kv)
    out = subprocess.run([TEST, '--gtest_filter=Lattice.RubiconOffline'], env=env, capture_output=True, text=True)
    print('\n'.join(l for l in out.stdout.splitlines() if l.startswith('RUBICON')))


if __name__ == '__main__':
    main()
