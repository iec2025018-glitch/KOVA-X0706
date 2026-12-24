#!/usr/bin/env python3
"""cloud z-alignment anchor (25 Dec, phantom terrain at the reconf lap-2 start, R7_passage_lean x 0.2: the L2 clouds were
aligned to a map patch the L2 itself had written 0.12 m below the base z, the camera wrote at the base z -> 0.115 m
false step -> lift 80 mm, path_blocked). zalign() must keep small frame-drift corrections and refuse large offsets.
Run: python3 test_cloud_zalign.py"""
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import elevation_mapper as em  # noqa: E402


def mapper(map_level, mx=0.04):
    N, res = 80, 0.05
    o = types.SimpleNamespace(ox=-2.0, oy=-2.0, res=res, N=N, h=np.full((N, N), map_level), stats={},
                              cloud_zalign_flat=0.02, cloud_zalign_gate=0.15, cloud_zalign_min=30, cloud_zalign_max=mx)
    return o


def cloud(level, n=4000, seed=0):
    r = np.random.default_rng(seed)
    xy = r.uniform(-1.9, 1.9, (n, 2))
    return np.c_[xy, np.full(n, level) + r.normal(0, 0.002, n)]


def test_small_drift_is_still_corrected():
    o = mapper(-0.02)
    dz = em.ElevationMapper.zalign(o, cloud(0.0))
    assert dz is not None and abs(dz + 0.02) < 0.006, dz
    print('PASS test_small_drift_is_still_corrected', round(dz, 4))


def test_walked_map_is_not_followed():
    o = mapper(-0.12)                      # R7: map patch 0.12 m below the base-z level of the raw cloud
    dz = em.ElevationMapper.zalign(o, cloud(0.0))
    assert dz is None, dz
    assert abs(o.stats['cloud_dz_raw'] + 0.12) < 0.006
    print('PASS test_walked_map_is_not_followed (raw offset', o.stats['cloud_dz_raw'], '-> not applied)')


def test_old_behaviour_with_anchor_off():
    o = mapper(-0.12, mx=0.0)
    dz = em.ElevationMapper.zalign(o, cloud(0.0))
    assert dz is not None and abs(dz + 0.12) < 0.006, dz
    print('PASS test_old_behaviour_with_anchor_off', round(dz, 4))


if __name__ == '__main__':
    test_small_drift_is_still_corrected()
    test_walked_map_is_not_followed()
    test_old_behaviour_with_anchor_off()
