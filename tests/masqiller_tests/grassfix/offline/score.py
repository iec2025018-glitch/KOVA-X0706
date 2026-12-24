#!/usr/bin/env python3
"""Score a replay / live cells snapshot: lethal cells (terrain layer rule: step >= 0.05 m or slope >= 22 deg) in the
grass (outside the rocks), on open ground, and the rock detections (max step / height above ground on the rock)."""
import sys, json
import numpy as np
GRASS = (2.5, 8.5, -1.6, 1.6)
ROCKS = {'rock_hidden': (6.5, 0.0, 0.16, 0.13, 0.12), 'rock_small': (5.0, -0.9, 0.10, 0.08, 0.08)}
BOXES = {}                                  # --solids solids.json (grassfix2): boxes / cylinders (axis-aligned extents)
if '--solids' in sys.argv:
    i = sys.argv.index('--solids'); path = sys.argv[i + 1]; del sys.argv[i:i + 2]
    for o in json.load(open(path)):
        if o['kind'] == 'box':
            BOXES[o['name']] = (o['x'], o['y'], o['hx'], o['hy'], o['top'])


def score(x, y, z, step, slope, veg=None, xmax=None, corridor=None):
    leth = (np.nan_to_num(step) >= 0.05) | (np.nan_to_num(slope) >= 22.0)
    inrock = np.zeros_like(x, bool)
    for rx, ry, a, b, _ in ROCKS.values():
        inrock |= ((x - rx) / (a + 0.10)) ** 2 + ((y - ry) / (b + 0.10)) ** 2 <= 1
    for bx, by, a, b, _ in BOXES.values():
        inrock |= (np.abs(x - bx) <= a + 0.10) & (np.abs(y - by) <= b + 0.10)
    g = (x >= GRASS[0]) & (x <= GRASS[1]) & (y >= GRASS[2]) & (y <= GRASS[3]) & ~inrock
    if xmax is not None:
        g &= x <= xmax
    lane = g & (np.abs(y) <= 0.45)
    op = ~g & ~inrock & ((x < GRASS[0] - 0.1) | (x > GRASS[1] + 0.1) | (np.abs(y) > GRASS[3] + 0.1))
    r = dict(grass_cells=int(g.sum()), grass_lethal=int((leth & g).sum()), grass_lethal_pct=round(100 * float((leth & g).mean()) if g.any() else 0, 1),
             lane_cells=int(lane.sum()), lane_lethal=int((leth & lane).sum()), lane_lethal_pct=round(100 * float((leth & lane).mean()) if lane.any() else 0, 1),
             grass_z_p50=round(float(np.nanmedian(z[g])), 3) if g.any() else None,
             grass_z_p90=round(float(np.nanpercentile(z[g], 90)), 3) if g.any() else None,
             open_cells=int(op.sum()), open_lethal=int((leth & op).sum()))
    if veg is not None:
        r['grass_veg_pct'] = round(100 * float((veg[g] >= 1).mean()), 1) if g.any() else 0
        r['open_veg_cells'] = int((veg[op] >= 1).sum())
    for n, (rx, ry, a, b, top) in ROCKS.items():
        m = ((x - rx) / a) ** 2 + ((y - ry) / b) ** 2 <= 1.0
        mm = ((x - rx) / (a + 0.05)) ** 2 + ((y - ry) / (b + 0.05)) ** 2 <= 1.0
        r[n] = dict(cells=int(m.sum()), lethal=int((leth & mm).sum()), max_step=round(float(np.nanmax(step[mm])), 3) if mm.any() else None,
                    max_z=round(float(np.nanmax(z[m])), 3) if m.any() else None, true_top=top)
    for n, (bx, by, a, b, top) in BOXES.items():
        m = (np.abs(x - bx) <= a + 0.025) & (np.abs(y - by) <= b + 0.025)
        mm = (np.abs(x - bx) <= a + 0.05) & (np.abs(y - by) <= b + 0.05)
        hi = m & (z >= 0.5 * min(top, 0.3))
        r[n] = dict(cells=int(m.sum()), lethal=int((leth & mm).sum()), high=int(hi.sum()),
                    max_step=round(float(np.nanmax(step[mm])), 3) if mm.any() else None,
                    max_z=round(float(np.nanmax(z[m])), 3) if m.any() else None, true_top=top)
    return r


if __name__ == '__main__':
    D = np.load(sys.argv[1])
    xmax = float(sys.argv[2]) if len(sys.argv) > 2 else None
    if 'h' in D:
        N = D['h'].shape[0]; iy, ix = np.mgrid[0:N, 0:N]
        x = D['ox'] + (ix + 0.5) * D['res']; y = D['oy'] + (iy + 0.5) * D['res']; k = np.isfinite(D['s'])
        r = score(x[k], y[k], D['s'][k], D['step'][k], D['slope'][k], D['veg'][k] if 'veg' in D else None, xmax)
    else:
        r = score(D['x'], D['y'], D['z'], D['step_m'], D['slope_deg'], D['veg'] if 'veg' in D else None, xmax)
    print(json.dumps(r))
