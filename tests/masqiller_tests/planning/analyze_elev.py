"""Re-score a recorded elevation map (logs/cells_<tag>.npz) against the world SDF with a slope-aware edge mask:
a cell is an 'edge' (vertical face nearby) when the GT 3x3 height range exceeds what the local GT plane explains
by > 1 cm (the plain range test wrongly called every cell of a 10 deg board an edge).
Usage: python3 analyze_elev.py <tag> <world.sdf>"""
import json
import sys

import numpy as np

from sdf_ground import Ground


def stats_of(e):
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return None
    a = np.abs(e)
    return dict(n=int(len(e)), mean=round(float(e.mean()), 4), rmse=round(float(np.sqrt((e * e).mean())), 4),
                p95_abs=round(float(np.percentile(a, 95)), 4), within_2cm=round(float((a <= 0.02).mean()), 4))


tag, sdf = sys.argv[1], sys.argv[2]
d = np.load(f'logs/cells_{tag}.npz')
G = Ground(sdf)
c, wx, wy = d['cells'], d['wx'], d['wy']
g0z = float(d['g0'][2])
gh, who = G.height(wx, wy, return_name=True)
r = 0.05
nb = {(dx, dy): G.height(wx + dx * r, wy + dy * r) for dx in (-1, 0, 1) for dy in (-1, 0, 1)}
gx = (nb[(1, 0)] - nb[(-1, 0)]) / (2 * r)
gy = (nb[(0, 1)] - nb[(0, -1)]) / (2 * r)
dev = np.max([np.abs(nb[(dx, dy)] - (gh + gx * dx * r + gy * dy * r)) for dx in (-1, 0, 1) for dy in (-1, 0, 1)], 0)
edge = dev > 0.01
err = c[:, 2] + g0z - gh
out = dict(tag=tag, off_edges=stats_of(err[~edge]), edges=stats_of(err[edge]), objects={})
for name in sorted(set(who)):
    m = (who == name) & ~edge
    if m.sum() >= 5:
        slope_gt = np.degrees(np.arctan(np.hypot(gx[m], gy[m])))
        out['objects'][name or 'floor'] = dict(cells=int(m.sum()), err=stats_of(err[m]),
                                               slope_gt_deg=round(float(np.median(slope_gt)), 2),
                                               slope_map_deg=round(float(np.nanmedian(c[m, 4])), 2),
                                               lethal_steps=int(np.sum(c[m, 5] >= 0.05)))
print(json.dumps(out))
