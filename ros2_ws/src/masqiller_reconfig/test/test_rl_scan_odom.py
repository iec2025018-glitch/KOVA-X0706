"""Scan reference right after start-up and position while /odometry/filtered is late (2 Jan 2027)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import rl_skill_core as C  # noqa: E402

WHEELS = np.array([[0.14, 0.24], [0.14, -0.24], [-0.14, 0.24], [-0.14, -0.24]])


def test_reference_under_wheels_when_mapped():
    h = np.full(len(C.SCAN2), 0.5)
    assert C.ground_ref(h, C.SCAN2, np.full(4, 0.1), WHEELS) == (0.1, False)


def test_reference_from_near_cells_when_nothing_under_the_wheels():
    h = np.where(C.SCAN2[:, 0] > 0.34, 0.2, np.nan)
    ref, est = C.ground_ref(h, C.SCAN2, np.full(4, np.nan), WHEELS)
    assert est and abs(ref - 0.2) < 1e-9
    assert C.ground_ref(np.full(len(C.SCAN2), np.nan), C.SCAN2, np.full(4, np.nan), WHEELS) == (None, False)


def test_late_filtered_odometry_stays_in_the_map_frame():
    a = C.OdomAnchor()
    a.from_raw(1.0, 0.0, 0.0)
    a.filtered(5.0, 2.0, math.pi / 2)                  # map frame: same pose is (5, 2) heading +y
    x, y, yaw = a.from_raw(1.5, 0.0, 0.0)              # drove 0.5 m ahead, filtered missing
    assert abs(x - 5.0) < 1e-9 and abs(y - 2.5) < 1e-9 and abs(yaw - math.pi / 2) < 1e-9


def test_no_filtered_odometry_leaves_raw_pose():
    assert C.OdomAnchor().from_raw(1.0, 2.0, 0.3) == (1.0, 2.0, 0.3)
