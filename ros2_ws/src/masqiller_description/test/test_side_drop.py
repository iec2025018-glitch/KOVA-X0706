import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import side_drop_core as c  # noqa: E402

D = (0.0, math.cos(1.134), -math.sin(1.134))
O = (0.215, 0.362, 0.19)


def test_drop_and_ground():
    flat = (0.0, 0.0, 0.0)
    assert c.is_drop(0.209, O, D, flat) is False
    assert c.is_drop(0.30, O, D, flat) is True
    assert c.is_drop(math.inf, O, D, flat) is True
    assert c.is_drop(-math.inf, O, D, flat) is False
    assert c.is_drop(math.nan, O, D, flat) is None


def test_side_slope_is_not_a_drop():
    t = math.tan(math.radians(20))
    plane = c.ground_plane([(x, y, -t * y) for x in (0.14, -0.14) for y in (0.238, -0.238)])
    r = (O[2] + t * O[1]) / (-D[2] - t * D[1])          # distance to the sloped ground
    assert c.is_drop(r, O, D, plane) is False


def test_latch():
    l = c.Latch()
    assert not l.update(True) and l.update(True)
    assert l.update(None) and all(l.update(False) for _ in range(4)) and not l.update(False)


def test_filter():
    assert c.filter_twist(0.3, 0.2, 0.1, set()) == (0.3, 0.2, 0.1)
    assert c.filter_twist(0.3, 0.2, 0.0, {'fl', 'bl'}) == (0.3, 0.0, 0.0)       # drive along, not towards
    assert c.filter_twist(0.3, -0.2, 0.0, {'fl', 'bl'}) == (0.3, -0.2, 0.0)     # away is free
    assert c.filter_twist(0.3, 0.0, 0.0, {'fl'}) == (0.0, 0.0, 0.0)             # edge starts ahead
    assert c.filter_twist(-0.3, 0.0, 0.0, {'fl'}) == (-0.3, 0.0, 0.0)
    assert c.filter_twist(-0.3, 0.0, 0.0, {'br'}) == (0.0, 0.0, 0.0)
    assert c.filter_twist(0.0, 0.2, 0.0, {'fr', 'br'}) == (0.0, 0.2, 0.0)
    for drops in ({'fl'}, {'br'}, {'fl', 'bl'}, {'fl', 'br'}, set(c.CORNERS)):
        for vx in (-0.3, 0.3):
            for vy in (-0.3, 0.0, 0.3):
                for wz in (-1.0, 0.0, 1.0):
                    o = c.filter_twist(vx, vy, wz, drops)
                    assert all(c.SIDE[k] * (o[1] + o[2] * c.X[k]) <= 1e-3 for k in drops), (drops, vx, vy, wz, o)
                    assert all(abs(b) <= abs(a) + 1e-3 for a, b in zip((vx, vy, wz), o))
