#!/usr/bin/env python3
"""analyse.py mounts.npz : per mount variant, from one static-rig L2 cloud (robot at lift h, width w):
returns / self hits / ground-ring start per side (from the body edge) / hits on the low boxes and overhang bars /
clear_m of reconfig_core.path_clearance after fusing the cloud with the mapper's fuse_world (reverse, left, right)."""
import math, os, sys, numpy as np, yaml
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import elevation_mapper as em, reconfig_core as rc
D = os.path.dirname(os.path.realpath(__file__))
V = {'fin': ('inv10', 0, 0), 'finwide': ('inv10', 0.108, 0.08), 'finnarrow': ('inv10', -0.12, 0),   # URDF default (= inv10 pose)
     'inv10': ('inv10', 0, 0), 'inv25': ('inv25', 0, 0), 'tilt40r': ('tilt40r', 0, 0), 'invp30r': ('invp30r', 0, 0),
     'inv0': ('invdeck', 0, 0), 'invwide': ('invdeck', 0.108, 0.08), 'invnarrow': ('invdeck', -0.12, 0), 'raised': ('raised', 0, 0),
     'tilt40': ('tilt40', 0, 0), 'tilt30': ('tilt30', 0, 0), 'invp30': ('invp30', 0, 0), 'up': (None, 0, 0)}
OBJ = {'rear_box': (-0.8, 0.0, 0.25, 1.0, 0.0, 0.12), 'left_box': (0.0, 0.9, 1.0, 0.25, 0.0, 0.12),
       'right_box': (0.0, -0.628, 1.0, 0.25, 0.0, 0.12), 'bar_front': (1.0, 0.0, 0.1, 1.2, 0.70, 0.85),
       'bar_rear': (-1.4, 0.0, 0.1, 1.2, 0.70, 0.85)}
HL, HB = 0.24, 0.353
SELF = dict(x0=-0.30, x1=0.30, ym=0.50)       # current mapper self box (base frame, all z)


def T_of(cal):
    if cal is None:
        xyz, rpy = [-0.06, 0, 0.3585], [0, 0, 0]
    else:
        j = yaml.safe_load(open(os.path.join(D, cal + '.yaml')))['joints']['lidar_link_joint']; xyz, rpy = j['xyz'], j['rpy']
    return em.rpy_to_R(*rpy), np.array(xyz, float)


def run(npz):
    d = np.load(npz); rows = []
    for k in d.files:
        name = k.split('_')[1]
        base = name[:-1] if name.endswith('n') and name[:-1] in V else name
        if base not in V:
            continue
        cal, w, h = V[base]; R, t = T_of(cal)
        p = d[k]; n = len(p); p = p[np.isfinite(p).all(1)]
        pb = p @ R.T + t; pb[:, 2] += 0.12 + h            # base_footprint frame (z above ground)
        x, y, z = pb.T
        inobj = np.zeros(len(pb), bool); hits = {}
        for o, (ox, oy, sx, sy, z0, z1) in OBJ.items():
            m = (np.abs(x - ox) < sx / 2 + 0.02) & (np.abs(y - oy) < sy / 2 + 0.02) & (z > z0 - 0.02) & (z < z1 + 0.02) & (z > 0.02)
            hits[o] = int(m.sum()); inobj |= m
        ground = (z < 0.025) & ~inobj
        selfm = ~inobj & ~ground & (np.abs(x) < 0.45) & (np.abs(y) < 0.60)
        sx_ = x[selfm]; sy_ = y[selfm]
        ext = dict(x=[round(float(sx_.min()), 3), round(float(sx_.max()), 3)], y=[round(float(sy_.min()), 3), round(float(sy_.max()), 3)],
                   z=round(float(z[selfm].max()), 3)) if selfm.any() else {}
        # ground ring start, from the body edge, in 4 sectors (|angle| < 20 deg about each axis)
        ring = {}
        for nm, ang, edge in (('front', 0, HL), ('rear', 180, HL), ('left', 90, HB + w), ('right', -90, HB + w)):
            a = np.degrees(np.arctan2(y, x)); da = np.abs((a - ang + 180) % 360 - 180)
            m = ground & (da < 20)
            ring[nm] = round(float(np.hypot(x[m], y[m]).min() / (1.0 if True else 1) - edge), 2) if m.any() else None
        # through the mapper (fuse_world + the current static self box) and the policy's swept-corridor check
        o = em.ElevationMapper.__new__(em.ElevationMapper)
        o.N, o.res, o.size = 160, 0.05, 8.0; o.h = np.full((160, 160), np.nan); o.v = np.full((160, 160), np.nan); o.ox = o.oy = -4.0
        o.last_t = None; o.q_time = 2e-6; o.gate_sigma = 3.0; o.gate_min = 0.03; o.slope_win = 7; o.rough_win = 5
        # the mapper's new width-aware cloud self-filter (cloud_self_keep defaults), not the old static box
        hw = max(0.37 + w, 0.30) + 0.03
        selfbox = (x > -0.32) & (x < 0.32) & (np.abs(y) < hw)
        keep = ~selfbox & (z < 0.6 + 0.0) & (np.hypot(x, y) < 5.6)
        leak = int((selfm & ~selfbox).sum())                 # robot hits the filter misses (must be 0)
        pw = pb[keep].copy(); pw[:, 2] -= h                 # map heights relative to the base footprint plane
        o.fuse_world(pw, np.full(len(pw), 4e-4), 0.0)
        gx, gy, sl, st, ro, sup = o.layers(o.h)
        kn = np.isfinite(o.h); iy, ix = np.nonzero(kn)
        cells = dict(x=o.ox + (ix + 0.5) * 0.05, y=o.oy + (iy + 0.5) * 0.05, z=o.h[kn], step_m=st[kn], grad_x=gx[kn], grad_y=gy[kn])
        P = dict(rc.DEFAULTS)
        clr = {nm: rc.path_clearance(cells, (0, 0, 0), hd, P, w)['clear_m'] for nm, hd in (('rev', math.pi), ('left', math.pi / 2), ('right', -math.pi / 2), ('fwd', 0.0))}
        rows.append(dict(v=name, w=w, h=h, rays=n, returns_pct=round(100 * len(p) / n), self_hits=int(selfm.sum()),
                         self_removed_by_box=int((selfbox).sum()), self_leak=leak, ring_from_edge=ring, hits=hits, clear_m=clr, self_ext=ext,
                         known_cells=int(kn.sum())))
    return rows


if __name__ == '__main__':
    import json
    for r in run(sys.argv[1]):
        print(json.dumps(r))
