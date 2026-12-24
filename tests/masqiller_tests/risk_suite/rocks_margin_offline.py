#!/usr/bin/env python3
"""rocks_margin_offline.py: offline check of the rocks margin (obstacle_stop_h 0.11 vs rock height), no sim, no code change.
Synthetic 5 cm elevation map like the course: flat deck, one 160 x 80 mm box rock between the wheel tracks at u = 0.6 m
ahead of the footprint edge, Gaussian z noise sigma per cell (the mapper's depth noise at 2-3 m is ~1-1.5 cm), step layer =
max drop to the 4 neighbours (noisy), gradients by central differences. path_clearance() from the LIVE reconfig_core
(read-only import) decides: blocked = clear_m finite (an obstacle cell group inside obstacle_check_m).
Also prints the lift the policy would plan for the same rock (protrude rule: h + clearance - belly, capped at H_MAX)."""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import reconfig_core as rc  # noqa: E402

RES = 0.05


def cellmap(h, sigma, rng, plane_err=0.0, x_rock=0.24 + 0.6):
    xs = np.arange(-0.6, 2.5, RES) + RES / 2
    ys = np.arange(-1.0, 1.0, RES) + RES / 2
    X, Y = np.meshgrid(xs, ys)
    Z = np.where((np.abs(X - x_rock) < 0.08) & (np.abs(Y) < 0.04 + 1e-9), h, 0.0)
    # a cell partly covered by the box reads the max (the mapper keeps the max per cell): 160 x 80 box on a 5 cm grid
    Z = np.where((np.abs(X - x_rock) < 0.08 + RES / 2) & (np.abs(Y) < 0.04 + RES / 2), h, 0.0)
    Z = Z + rng.normal(0.0, sigma, Z.shape)
    Z[:, :] += 0.0
    # plane error: the deck BESIDE / behind the robot reads lower by plane_err (patches fused at another base z)
    gy, gx = np.gradient(Z, RES)
    st = np.zeros_like(Z)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        st = np.maximum(st, Z - np.roll(np.roll(Z, dx, 1), dy, 0))
    st = np.where(st > 0.015, st, 0.0)
    Z = Z - np.where(X < 0.0, plane_err, 0.0)
    return dict(x=X.ravel(), y=Y.ravel(), z=Z.ravel(), grad_x=gx.ravel(), grad_y=gy.ravel(), step_m=st.ravel(),
                rough_m=np.zeros(Z.size), slope_deg=np.degrees(np.arctan(np.hypot(gx, gy))).ravel())


def main():
    P = dict(rc.DEFAULTS)
    N = 60
    print(f"obstacle_stop_h {P['obstacle_stop_h']} obstacle_step_tol {P['obstacle_step_tol']} belly {P['belly_clearance']} "
          f"clearance {P['clearance']} H_MAX {rc.H_MAX}; physical clearance at full lift = {P['belly_clearance'] + rc.H_MAX:.3f} m")
    print('rock_mm  sigma_mm  blocked/N   planned_lift_mm  belly_gap_at_lift_mm')
    for sigma in (0.0, 0.005, 0.010, 0.015):
        for h in (0.080, 0.090, 0.095, 0.100, 0.105, 0.110, 0.120, 0.130):
            rng = np.random.default_rng(1)
            b = 0
            for _ in range(N):
                o = rc.path_clearance(cellmap(h, sigma, rng), (0.0, 0.0, 0.0), 0.0, P)
                b += math.isfinite(o['clear_m'])
            lift = min(rc.H_MAX, max(0.0, h + P['clearance'] - P['belly_clearance']))
            gap = P['belly_clearance'] + lift - h
            print(f"{h*1000:6.0f}  {sigma*1000:7.1f}  {b:4d}/{N}     {lift*1000:6.0f}            {gap*1000:6.0f}")


if __name__ == '__main__':
    main()
