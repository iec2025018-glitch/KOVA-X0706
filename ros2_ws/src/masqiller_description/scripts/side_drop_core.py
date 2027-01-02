#!/usr/bin/env python3
"""Side-drop rules without ROS (change 66): is there ground under a side ToF, and what may the rover still do."""
import math

CORNERS = ('fl', 'fr', 'bl', 'br')
SIDE = {'fl': 1, 'fr': -1, 'bl': 1, 'br': -1}                  # +1 = left
X = {'fl': 0.215, 'fr': 0.215, 'bl': -0.215, 'br': -0.215}     # sensor x in base_link (m)


def ground_plane(pts):
    """Least-squares z = a x + b y + c through the wheel contact points [(x, y, z), ...]."""
    n = len(pts)
    mx, my, mz = (sum(p[i] for p in pts) / n for i in range(3))
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    sxz = sum((p[0] - mx) * (p[2] - mz) for p in pts)
    syz = sum((p[1] - my) * (p[2] - mz) for p in pts)
    det = sxx * syy - sxy * sxy
    if det < 1e-9:
        return 0.0, 0.0, mz
    a, b = (sxz * syy - syz * sxy) / det, (syz * sxx - sxz * sxy) / det
    return a, b, mz - a * mx - b * my


def is_drop(r, origin, direction, plane, depth=0.08):
    """r: measured distance (inf = nothing there, -inf = closer than the sensor can read, nan = unreliable).
    -> True / False / None (no information). origin, direction: sensor beam in the ground-plane frame."""
    if math.isnan(r) or direction[2] > -0.5:
        return None
    if r == math.inf:
        return True
    if r == -math.inf:
        return False
    p = [origin[i] + direction[i] * r for i in range(3)]
    a, b, c = plane
    return p[2] < a * p[0] + b * p[1] + c - depth


class Latch:
    """On after n_on drop readings in a row, off after n_off ground readings in a row. No reading = no change."""

    def __init__(self, n_on=2, n_off=5):
        self.n_on, self.n_off, self.on, self.n = n_on, n_off, False, 0

    def update(self, drop):
        if drop is None:
            return self.on
        if drop == self.on:
            self.n = 0
        else:
            self.n += 1
            if self.n >= (self.n_on if drop else self.n_off):
                self.on, self.n = drop, 0
        return self.on


def filter_twist(vx, vy, wz, drops, eps=1e-3):
    """drops: set of corners over a drop. Removes motion towards it, never adds speed.
    - no corner may move sideways towards its drop (vy + wz * x);
    - seen at the front only (rear of that side still on ground): the edge may run across the path, no forward motion;
      seen at the rear only: no backward motion."""
    if not drops:
        return vx, vy, wz
    for front, rear in (('fl', 'bl'), ('fr', 'br')):
        if front in drops and rear not in drops and vx > 0.0:
            vx = 0.0
        if rear in drops and front not in drops and vx < 0.0:
            vx = 0.0

    def bounds(w):
        lo, hi = -math.inf, math.inf
        for c in drops:
            lim = -w * X[c]
            if SIDE[c] > 0:
                hi = min(hi, lim)
            else:
                lo = max(lo, lim)
        return lo, hi

    if all(SIDE[c] * (vy + wz * X[c]) <= eps for c in drops):
        return vx, vy, wz
    lo, hi = bounds(wz)
    if lo <= hi:
        nvy = min(max(vy, lo), hi)
        if abs(nvy) <= abs(vy) + eps:
            return vx, nvy, wz
    lo, hi = bounds(0.0)
    return vx, min(max(vy, lo), hi) if lo <= hi else 0.0, 0.0
