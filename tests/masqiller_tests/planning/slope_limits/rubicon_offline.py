#!/usr/bin/env python3
"""Offline check of the slope-limit variants on the Rubicon gate terrain (no sim, no ROS).

There are no bags of the Rubicon gates, so the terrain comes from the world itself: rt_rubicon.sdf builds the ground
from Heightmap.png (513 x 513, 8 bit, 37.5 x 37.5 x 5 m, centred at 0). Checked against the ground-truth z of the
logged goal poses (std 1 cm, see --check). Rock / stump colliders are separate meshes and are NOT modelled here.

Per variant it reports
  * lethal share of the gate area (isotropic slope cap, + inflation by the inscribed radius), the share at each
    goal cell, and
  * whether each leg start -> goal of the gate sequence has an admissible path: Dijkstra on a 0.1 m grid with
    16-connected moves (so ~27 deg switchbacks exist), checking each move against the variant:
      old       iso cap (60 deg crossing) + uphill along the move <= climb@0.1   (the 11 Dec overlay;
                uphill_lethal used the robot->cell sightline, approximated here by the move direction)
      dir       param-only v2 overlay: iso cap from a 75 deg crossing, capped by the downhill limit, + uphill as old
      critic    v2 critic overlay: costmap lethal only at the stability limit (22 deg); the MPPI critic forbids
                along-track uphill > climb@0.1 (speed-dependent), downhill > downhill_max, lateral > lateral_max
  Grades use a plane fit over a ~0.5 m window (robot scale; the elevation mapper uses a 0.35 m median gradient).

  python3 rubicon_offline.py [--check] [--window 7]
"""
import argparse
import heapq
import math
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import motor_slope_limits as msl  # noqa: E402
import yaml  # noqa: E402

PNG = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models/roboterrain/rubicon/materials/textures/Heightmap.png')
SIZE, ZMAX = 37.5, 5.0
START = (-8.5, -1.0)
GOALS = [(-8.5, 1.5), (-6.5, 2.0), (-6.5, 0.0), (-9.5, 0.0), (-10.5, 2.0), (-11.5, 0.5), (-11.0, -1.5), (-9.0, -2.0),
         (-7.5, -1.0), (-8.5, -1.0)]
# logged ground truth (gate results, 11 Dec): x, y, z
GT = [(-8.5, -1.0, 3.963), (-8.538, 1.4, 3.957), (-6.613, 1.957, 3.792), (-6.537, 0.064, 3.764), (-6.82, -1.81, 3.835),
      (-3.562, 0.82, 3.475), (-7.083, 2.412, 3.806), (-6.85, -0.271, 3.819)]
STAB = 22.0            # stability lethal (nav2_params: min(fore/aft 24, side 30 at home width) - 2)
INSCRIBED = 0.26       # footprint half width 0.24 + padding 0.02: inflation makes these cells 253 (blocked)
AREA = (-15.0, -1.0, -6.0, 6.0)   # x0 x1 y0 y1 of the analysed area (gate goals + the eta0.6 goal-6 excursion)


def load():
    a = np.array(Image.open(PNG)).astype(float)
    if a.ndim == 3:
        a = a[..., 0]
    return a / 255.0 * ZMAX          # row 0 = +y edge (checked by --check)


def height_at(H, x, y):
    n = H.shape[0]
    c = (x + SIZE / 2) / SIZE * (n - 1)
    r = (SIZE / 2 - y) / SIZE * (n - 1)
    c0, r0 = int(math.floor(c)), int(math.floor(r))
    fc, fr = c - c0, r - r0
    return ((1 - fr) * ((1 - fc) * H[r0, c0] + fc * H[r0, c0 + 1]) + fr * ((1 - fc) * H[r0 + 1, c0] + fc * H[r0 + 1, c0 + 1]))


def gradients(H, win):
    """least-squares plane fit over a win x win window of heightmap samples -> dz/dx, dz/dy (world axes)."""
    n = H.shape[0]
    d = SIZE / (n - 1)
    k = win // 2
    off = np.arange(-k, k + 1) * d
    Xo, Yo = np.meshgrid(off, -off)                 # columns -> +x, rows -> -y
    sxx = (Xo ** 2).sum()
    syy = (Yo ** 2).sum()
    gx = np.zeros_like(H)
    gy = np.zeros_like(H)
    P = np.pad(H, k, mode='edge')
    for i in range(win):
        for j in range(win):
            sh = P[i:i + n, j:j + n]
            gx += Xo[i, j] * sh
            gy += Yo[i, j] * sh
    return gx / sxx, gy / syy


def sample(F, x, y):
    n = F.shape[0]
    c = np.clip(np.rint((x + SIZE / 2) / SIZE * (n - 1)).astype(int), 0, n - 1)
    r = np.clip(np.rint((SIZE / 2 - y) / SIZE * (n - 1)).astype(int), 0, n - 1)
    return F[r, c]


def dijkstra(ok_node, ok_move, xs, ys, s, g):
    """ok_node[r, c] bool; ok_move(r, c, dr, dc) bool. Returns path length (m) or None."""
    R, C = ok_node.shape
    moves = [(dr, dc) for dr in range(-2, 3) for dc in range(-2, 3)
             if (dr, dc) != (0, 0) and math.gcd(abs(dr), abs(dc)) == 1]
    res = xs[1] - xs[0]
    dist = np.full((R, C), np.inf)
    dist[s] = 0.0
    pq = [(0.0, s)]
    while pq:
        d, (r, c) = heapq.heappop(pq)
        if (r, c) == g:
            return d
        if d > dist[r, c]:
            continue
        for dr, dc in moves:
            r2, c2 = r + dr, c + dc
            if not (0 <= r2 < R and 0 <= c2 < C) or not ok_node[r2, c2]:
                continue
            if not ok_move(r, c, dr, dc):
                continue
            nd = d + res * math.hypot(dr, dc)
            if nd < dist[r2, c2]:
                dist[r2, c2] = nd
                heapq.heappush(pq, (nd, (r2, c2)))
    return None


def erode(mask, cells):
    """True where no False cell lies within `cells` (disc); outside the array counts as True."""
    out = mask.copy()
    R, C = mask.shape
    k = int(math.ceil(cells))
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc > cells * cells:
                continue
            sh = np.ones_like(mask)          # sh[r, c] = mask[r + dr, c + dc]
            sh[max(0, -dr):R - max(0, dr), max(0, -dc):C - max(0, dc)] = \
                mask[max(0, dr):R - max(0, -dr), max(0, dc):C - max(0, -dc)]
            out &= sh
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='heightmap vs logged ground-truth z')
    ap.add_argument('--window', type=int, default=7, help='plane-fit window in heightmap samples (0.073 m each)')
    ap.add_argument('--res', type=float, default=0.1)
    a = ap.parse_args()
    H = load()
    if a.check:
        d = [z - height_at(H, x, y) for x, y, z in GT]
        print('GT z - heightmap z (m):', np.round(d, 3), 'std %.3f' % np.std(d))
    gx, gy = gradients(H, a.window)
    x0, x1, y0, y1 = AREA
    xs = np.arange(x0, x1 + 1e-9, a.res)
    ys = np.arange(y1, y0 - 1e-9, -a.res)          # row 0 = +y
    X, Y = np.meshgrid(xs, ys)
    GX, GY = sample(gx, X, Y), sample(gy, X, Y)
    S = np.degrees(np.arctan(np.hypot(GX, GY)))
    print(f'area x {x0}..{x1} y {y0}..{y1}: slope median {np.median(S):.1f}, p75 {np.percentile(S, 75):.1f}, '
          f'p90 {np.percentile(S, 90):.1f}, max {S.max():.1f} deg (window {a.window} x 0.073 m)')

    def rc(p):
        return (int(round((y1 - p[1]) / a.res)), int(round((p[0] - x0) / a.res)))

    tan = lambda d: math.tan(math.radians(d))  # noqa: E731
    var = yaml.safe_load(open(msl.MM))['variants']
    legs = [(START, GOALS[0])] + list(zip(GOALS[:-1], GOALS[1:]))
    print('goal slopes (deg):', ' '.join(f'{S[rc(g)]:.1f}' for g in GOALS))
    rows = []
    for name, tag in (('jgb37_520_12v_330rpm', 'eta0.297'), ('jgb37_520_12v_330rpm_eta06', 'eta0.6')):
        L = msl.limits(msl.constants(var[name]), msl.ROBOT_MASS_KG, 0.04, 11.1, 0.05, 0.015, 0.3, 0.1, 60.0)
        V2 = msl.limits_v2(L)
        up = L['climb']
        models = {
            'old': dict(iso=L['iso'], up=up, down=None, lat=None),
            'dir': dict(iso=V2['iso_dir'], up=up, down=None, lat=None),
            'critic': dict(iso=STAB, up=up, down=V2['down_max'], lat=V2['lat_max']),
        }
        for mname, M in models.items():
            ok = S < M['iso']
            okn = erode(ok, INSCRIBED / a.res)
            lethal = 1.0 - ok.mean()
            blocked = 1.0 - okn.mean()
            tu = tan(M['up'])
            td = tan(M['down']) if M['down'] else None
            tl = tan(M['lat']) if M['lat'] else None

            def ok_move(r, c, dr, dc, tu=tu, td=td, tl=tl):
                # gradient at the move midpoint (nearest of the two ends' mean); direction in world axes
                gxm = 0.5 * (GX[r, c] + GX[r + dr, c + dc])
                gym = 0.5 * (GY[r, c] + GY[r + dr, c + dc])
                ux, uy = dc, -dr
                n = math.hypot(ux, uy)
                along = (gxm * ux + gym * uy) / n
                if along > tu:
                    return False
                if td is not None and -along > td:
                    return False
                if tl is not None and abs(gxm * uy - gym * ux) / n > tl:
                    return False
                return True
            res = []
            for s, g in legs:
                gs, gg = rc(s), rc(g)
                if not okn[gg]:
                    res.append('L')        # goal in lethal / inscribed cost
                    continue
                okn2 = okn.copy()
                okn2[gs] = True            # footprint clearing: the start cell is always free
                d = dijkstra(okn2, ok_move, xs, ys, gs, gg)
                straight = math.hypot(g[0] - s[0], g[1] - s[1])
                res.append('-' if d is None else f'{d / straight:.1f}')
            rows.append((tag, mname, M, lethal, blocked, res))
    print('\nleg i: start(or goal i-1) -> goal i. Cell = path length / straight line; L = goal cell lethal/inscribed;'
          ' - = no admissible path (eroded by the inscribed radius; rocks not modelled)')
    print(f"{'motor':9s} {'model':7s} {'iso':>5s} {'up':>4s} {'down':>5s} {'lat':>5s} {'lethal':>7s} {'blocked':>8s}  "
          + ' '.join(f'g{i + 1:<3d}' for i in range(len(legs))))
    for tag, mname, M, lethal, blocked, res in rows:
        f = lambda v: f'{v:5.1f}' if v else '    -'  # noqa: E731
        print(f"{tag:9s} {mname:7s} {M['iso']:5.1f} {M['up']:4.1f} {f(M['down'])} {f(M['lat'])} {lethal * 100:6.0f}% "
              f"{blocked * 100:7.0f}%  " + ' '.join(f'{r:4s}' for r in res))


if __name__ == '__main__':
    main()
