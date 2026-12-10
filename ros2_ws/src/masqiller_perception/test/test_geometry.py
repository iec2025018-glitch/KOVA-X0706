"""Geometry + feature sanity checks (no ROS needed): python3 -m pytest test/"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from masqiller_perception import features as F  # noqa: E402

K = (465.6, 465.6, 320.0, 240.0)
R_BC = F.rot_y(0.261799) @ F.optical_to_link()
T_BC = np.array([0.102474, 0.0, 0.506315])


def test_ground_hit_matches_projection():
    rng, xy = F.ground_range_grid((480, 640), 32, 160, K, R_BC, T_BC, 8.0)
    i, j = 5, 10                                    # a patch centre on the ground
    assert np.isfinite(rng[i, j])
    p = np.array([xy[i, j, 0], xy[i, j, 1], 0.0]) - T_BC
    pc = R_BC.T @ p
    u, v = K[0] * pc[0] / pc[2] + K[2], K[1] * pc[1] / pc[2] + K[3]
    assert abs(u - (j + 0.5) * 32) < 1e-6 and abs(v - (160 + (i + 0.5) * 32)) < 1e-6


def test_bottom_row_is_close_ahead():
    rng, xy = F.ground_range_grid((480, 640), 32, 160, K, R_BC, T_BC, 8.0)
    assert 0.5 < xy[-1, 10, 0] < 0.8 and abs(xy[-1, 9:11, 1]).max() < 0.1


def test_feature_shape():
    img = (np.random.default_rng(0).random((240, 320, 3)) * 255).astype(np.uint8)
    f = F.patch_features(img, 16, 80, np.zeros((10, 20)))
    assert f.shape == (10, 20, F.N_RGB) and np.isfinite(f).all()
    d = np.full((240, 320), 2.0, np.float32)
    f = F.patch_features(img, 16, 80, np.zeros((10, 20)), d, tuple(k / 2 for k in K), R_BC)
    assert f.shape == (10, 20, F.N_RGB + F.N_DEPTH)
