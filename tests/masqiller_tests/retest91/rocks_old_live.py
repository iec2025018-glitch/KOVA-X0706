#!/usr/bin/env python3
"""rocks_confirm_eval.py (mapfix 25 Dec, change_reasons/35): blocks per 60 consecutive maps of the rocks_margin_offline
synthetic course (160 x 80 mm box rock 0.6 m ahead of the footprint edge, 5 cm cells, variance layer = sigma^2), for
  live      the LIVE path_clearance, one map acts (today)
  k1        the staged sigma-discounted test (obstacle_noise_k 1.0, change 17), one map acts
  conf      staged k1 + the staged 2-of-3 map confirm (reconfig_policy.ObstacleConfirm), independent noise per map
  conf_r8   the same with map noise correlated between consecutive maps (AR(1), rho 0.8: the mapper is a Kalman fusion,
            so consecutive maps share most of their noise -- the honest case for a temporal confirm)
  k0conf    confirm alone (obstacle_noise_k 0)
'blocked' = the clear the stop logic uses is finite (an obstacle within obstacle_check_m). The robot stands still, so the
confirm sees the same rock in all 60 maps (worst case for noise: a moving robot sees it in ~14 maps before it passes).
Run with ROS sourced (reconfig_policy imports rclpy). Staged tree = ../ros2_ws/src."""
import os, sys, math, importlib.util
import numpy as np
H = os.path.expanduser('~/swerve_metrics/masqiller_tests/results/fix6h/mapfix/eval')
ST = os.path.join(H, '..', 'ros2_ws', 'src', 'masqiller_reconfig', 'scripts')
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/risk_suite'))
import rocks_margin_offline as ro  # noqa: E402  (imports the LIVE reconfig_core as ro.rc)
_s=importlib.util.spec_from_file_location('rc_old', os.path.expanduser('~/swerve_metrics/masqiller_tests/retest91/rc_pre_mapfix.py')); live=importlib.util.module_from_spec(_s); _s.loader.exec_module(live)


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


sys.path.insert(0, ST)
st = load('rc_staged', os.path.join(ST, 'reconfig_core.py'))
sys.modules['reconfig_core'] = st
rp = load('rp_staged', os.path.join(ST, 'reconfig_policy.py'))
RES = ro.RES


def cellmap(h, sigma, noise, x_rock=0.24 + 0.6):
    """ro.cellmap with the noise field given (so it can be correlated between maps)."""
    xs = np.arange(-0.6, 2.5, RES) + RES / 2
    ys = np.arange(-1.0, 1.0, RES) + RES / 2
    X, Y = np.meshgrid(xs, ys)
    Z = np.where((np.abs(X - x_rock) < 0.08 + RES / 2) & (np.abs(Y) < 0.04 + RES / 2), h, 0.0) + noise
    gy, gx = np.gradient(Z, RES)
    stp = np.zeros_like(Z)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        stp = np.maximum(stp, Z - np.roll(np.roll(Z, dx, 1), dy, 0))
    stp = np.where(stp > 0.015, stp, 0.0)
    return dict(x=X.ravel(), y=Y.ravel(), z=Z.ravel(), grad_x=gx.ravel(), grad_y=gy.ravel(), step_m=stp.ravel(),
                rough_m=np.zeros(Z.size), slope_deg=np.degrees(np.arctan(np.hypot(gx, gy))).ravel(),
                variance=np.full(Z.size, sigma * sigma))


def shape():
    return (len(np.arange(-1.0, 1.0, RES)), len(np.arange(-0.6, 2.5, RES)))


def run(h, sigma, N=60, rho=0.0, seed=1):
    rng = np.random.default_rng(seed)
    P1 = dict(st.DEFAULTS); P0 = dict(st.DEFAULTS, obstacle_noise_k=0.0); PL = dict(live.DEFAULTS)
    cf1 = rp.ObstacleConfirm(P1['obstacle_confirm_n'], P1['obstacle_confirm_m'], P1['obstacle_confirm_window_s'])
    cf0 = rp.ObstacleConfirm(P1['obstacle_confirm_n'], P1['obstacle_confirm_m'], P1['obstacle_confirm_window_s'])
    pose = (0.0, 0.0, 0.0)
    n = dict(live=0, k1=0, conf=0, k0conf=0)
    noise = rng.normal(0.0, sigma, shape())
    for i in range(N):
        if i:
            noise = rho * noise + math.sqrt(1 - rho * rho) * rng.normal(0.0, sigma, shape())
        c = cellmap(h, sigma, noise)
        t = 0.25 * i
        n['live'] += math.isfinite(live.path_clearance(c, pose, 0.0, PL)['clear_m'])
        r1 = st.path_clearance(c, pose, 0.0, P1); n['k1'] += math.isfinite(r1['clear_m'])
        o1, _ = cf1.update(i, t, r1, pose, 0.0); n['conf'] += math.isfinite(o1['clear_m'])
        o0, _ = cf0.update(i, t, st.path_clearance(c, pose, 0.0, P0), pose, 0.0); n['k0conf'] += math.isfinite(o0['clear_m'])
    return n


if __name__ == '__main__':
    N = 60
    print(f'blocks per {N} maps (rock 0.6 m ahead; staged confirm n/m = {st.DEFAULTS["obstacle_confirm_n"]}/'
          f'{st.DEFAULTS["obstacle_confirm_m"]}, obstacle_noise_k {st.DEFAULTS["obstacle_noise_k"]})')
    print('rock_mm sigma_mm   live    k1   conf  conf_r8  k0conf')
    for sigma in (0.0, 0.005, 0.010, 0.015):
        for h in (0.090, 0.100, 0.105, 0.110, 0.120, 0.130):
            a = run(h, sigma, N)
            b = run(h, sigma, N, rho=0.8)
            print(f'{h*1000:6.0f} {sigma*1000:7.1f}  {a["live"]:4d}  {a["k1"]:4d}  {a["conf"]:4d}  {b["conf"]:6d}  {a["k0conf"]:6d}')
