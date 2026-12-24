#!/usr/bin/env python3
"""cloud z-alignment (25 Dec). R7: the L2 clouds were aligned to a map patch the L2 itself had written 0.12 m below the
base z, the camera wrote at the base z -> 0.115 m false step at the reconf lap-2 start (anchor: cloud_zalign_max).
R8: with the 4 cm anchor the L2 still followed the map up to 4 cm while the camera followed the drifting base z ->
step_up / step_too_high (step_climb_max 0.04) at the lap-2 start; each accepted offset now also moves the base z
(cloud_zalign_base_gain), so camera and L2 write at the same level. Run: python3 test_cloud_zalign.py"""
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import elevation_mapper as em  # noqa: E402

N, RES = 80, 0.05


def mapper(map_level, mx=0.04, gain=1.0):
    o = types.SimpleNamespace(ox=-2.0, oy=-2.0, res=RES, N=N, h=np.full((N, N), float(map_level)), stats={}, z=0.0,
                              cloud_zalign_flat=0.02, cloud_zalign_gate=0.15, cloud_zalign_min=30,
                              cloud_zalign_max=mx, cloud_zalign_base_gain=gain)
    o.zalign = lambda pw: em.ElevationMapper.zalign(o, pw)
    return o


def cloud(level, n=4000, seed=0, x=(-1.9, 1.9)):
    r = np.random.default_rng(seed)
    xy = np.c_[r.uniform(x[0], x[1], n), r.uniform(-1.9, 1.9, n)]
    return np.c_[xy, np.full(n, level) + r.normal(0, 0.002, n)]


def write(o, pw):
    ix = np.floor((pw[:, 0] - o.ox) / RES).astype(int); iy = np.floor((pw[:, 1] - o.oy) / RES).astype(int)
    o.h[iy, ix] = pw[:, 2]


def test_small_drift_is_still_corrected():
    o = mapper(-0.02)
    dz = em.ElevationMapper.zalign(o, cloud(0.0))
    assert dz is not None and abs(dz + 0.02) < 0.006, dz
    print('PASS test_small_drift_is_still_corrected', round(dz, 4))


def test_walked_map_is_not_followed():
    o = mapper(-0.12)
    assert em.ElevationMapper.zalign(o, cloud(0.0)) is None
    assert abs(o.stats['cloud_dz_raw'] + 0.12) < 0.006
    print('PASS test_walked_map_is_not_followed (raw', o.stats['cloud_dz_raw'], '-> not applied)')


def test_accepted_offset_moves_the_base_z():
    o = mapper(-0.03)
    pw = cloud(0.0)
    dz = em.ElevationMapper.apply_zalign(o, pw)
    assert abs(o.z - dz) < 1e-12 and abs(np.median(pw[:, 2]) + 0.03) < 0.006
    print('PASS test_accepted_offset_moves_the_base_z', round(o.z, 4))


def drift_run(gain, frames=60, drift=0.006):
    """base z error grows `drift` per frame (odom / IMU z integration). True ground 0. Each frame: the camera writes
    x in [0.5, 1.9] at the base-z error e (never aligned), the L2 writes x in [-1.9, 0.5] aligned. -> max |camera - L2|."""
    o = mapper(0.0, gain=gain)
    e_true = 0.0                          # base z error without feedback corrections
    worst = 0.0
    for k in range(frames):
        e_true += drift
        e = e_true + o.z                  # o.z: the corrections fed back so far
        write(o, cloud(e, seed=k, x=(0.5, 1.9)))                       # camera
        lid = cloud(e, seed=1000 + k, x=(-1.9, 0.5))
        em.ElevationMapper.apply_zalign(o, lid)
        write(o, lid)
        cam_lvl = np.median(o.h[:, int((1.2 - o.ox) / RES)]); lid_lvl = np.median(o.h[:, int((-1.0 - o.ox) / RES)])
        worst = max(worst, abs(cam_lvl - lid_lvl))
    return worst


def test_camera_and_lidar_stay_level_while_the_base_z_drifts():
    old, new = drift_run(0.0), drift_run(1.0)
    assert old >= 0.035, old             # R8: up to the 4 cm cap (= step_climb_max) apart
    assert new < 0.012, new
    print(f'PASS test_camera_and_lidar_stay_level_while_the_base_z_drifts (camera - L2: gain 0 {old:.3f} m, gain 1 {new:.3f} m)')


if __name__ == '__main__':
    test_small_drift_is_still_corrected()
    test_walked_map_is_not_followed()
    test_accepted_offset_moves_the_base_z()
    test_camera_and_lidar_stay_level_while_the_base_z_drifts()
