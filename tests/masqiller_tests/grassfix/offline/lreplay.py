#!/usr/bin/env python3
"""Offline replay of camera frames (drive.py record / tap.py) AND lidar clouds (yos/ltap.py) through the mapper's
fusion + vegetation layer, interleaved by stamp.  lreplay.py [--frames dir] [--clouds dir] [--veg 0|1] [--out f.npz]
[--set k=v ...] [--cloud_rate 5]"""
import argparse, glob, math, os, sys, time, types
import numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
import elevation_mapper as EM                      # noqa: E402
import vegetation_layer as VL                      # noqa: E402
ap = argparse.ArgumentParser()
ap.add_argument('--frames', default=''); ap.add_argument('--clouds', default=''); ap.add_argument('--veg', type=int, default=1)
ap.add_argument('--out', default=''); ap.add_argument('--set', nargs='*', default=[]); ap.add_argument('--cloud_rate', type=float, default=5.0)
ap.add_argument('--veg_clouds', type=int, default=1); ap.add_argument('--zalign', type=int, default=0); ap.add_argument('--dump', default=''); ap.add_argument('--size', type=float, default=8.0); ap.add_argument('--back', type=int, default=0); ap.add_argument('--back_xmin', type=float, default=-1e9); ap.add_argument('--colour', type=int, default=1); ap.add_argument('--texture', type=int, default=1)
a = ap.parse_args()
S = types.SimpleNamespace(size=a.size, res=0.05, recenter=0.5, gate_sigma=3.0, gate_min=0.03, q_time=2e-6, last_t=None,
                          slope_win=7, rough_win=5, sigma0=0.003, depth_k=0.004, att_sigma=math.radians(0.15))
S.N = int(round(S.size / S.res)); S.h = np.full((S.N, S.N), np.nan); S.v = np.full((S.N, S.N), np.nan); S.ox = S.oy = None
params = {}
for kv in a.set:
    k, v = kv.split('='); params[k] = (float(v) if v.replace('.', '', 1).replace('-', '', 1).isdigit() else v)
veg = VL.VegetationLayer(S.N, S.res, params) if a.veg else None
fc = 320 / np.tan(1.2043 / 2); KC = [fc, 0, 320, 0, fc, 240, 0, 0, 1]
ev = []
if a.frames:
    for f in sorted(glob.glob(a.frames + '/f*.npz')):
        ev.append((float(np.load(f)['stamp']), 'cam', f))
if a.clouds:
    last = -1e9
    for f in sorted(glob.glob(a.clouds + '/c*.npz')):
        t = float(np.load(f)['stamp'])
        if t - last >= 1.0 / a.cloud_rate - 1e-3:
            ev.append((t, 'cloud', f)); last = t
ev.sort()
if a.back:      # then drive back: the cloud frames in reverse order, lidar only (leg 2 of Y2b), stamps continuing
    cl = [e for e in ev if e[1] == 'cloud'][::-1]; t_end = ev[-1][0]
    cl = [e for e in cl if float(np.load(e[2])['pose'][0]) >= a.back_xmin]
    ev += [(t_end + 0.2 * (i + 1), 'cloud', f) for i, (_, _, f) in enumerate(cl)]
def quat_R(w, x, y, z): return EM.quat_to_R(x, y, z, w)
import inspect
CLK = {'cloud': True} if veg is not None and 'cloud' in inspect.signature(veg.observe).parameters else {}
ncam = ncl = 0; tobs = []; DZ = []; DUMP = []
def zalign(S, pw, flat_tol=0.02, gate=0.15, min_cells=30):
    ix = np.floor((pw[:, 0] - S.ox) / S.res).astype(np.int64); iy = np.floor((pw[:, 1] - S.oy) / S.res).astype(np.int64)
    ok = (ix >= 0) & (ix < S.N) & (iy >= 0) & (iy < S.N); f = iy[ok] * S.N + ix[ok]; z = pw[ok, 2]
    NN = S.N * S.N; zmx = np.full(NN, -np.inf); zmn = np.full(NN, np.inf)
    np.maximum.at(zmx, f, z); np.minimum.at(zmn, f, z); cnt = np.bincount(f, minlength=NN)
    h = S.h.reshape(-1); c = np.nonzero((cnt >= 2) & (zmx - zmn < flat_tol) & np.isfinite(h))[0]
    d = h[c] - zmx[c]; d = d[np.abs(d) < gate]
    return float(np.median(d)) if len(d) >= min_cells else None

for t, kind, f in ev:
    D = np.load(f)
    if kind == 'cam':
        depth, K = D['depth'], D['K']; fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        H, W = depth.shape; us, vs = np.arange(2, W, 4), np.arange(2, H, 4); uu, vv = np.meshgrid(us, vs)
        rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1).reshape(-1, 3)
        d = depth[np.ix_(vs, us)].reshape(-1).astype(np.float64)
        ok = np.isfinite(d) & (d > 0.25) & (d < 4.0); d = d[ok]; pc = rays[ok] * d[:, None]
        tb = D['T_bc']; Rbc = EM.quat_to_R(tb[3], tb[4], tb[5], tb[6]); tbc = tb[:3]
        pb = pc @ Rbc.T + tbc
        keep = ~((pb[:, 0] > -0.30) & (pb[:, 0] < 0.30) & (pb[:, 1] > -0.50) & (pb[:, 1] < 0.50))
        Rw = quat_R(*D['quat']); x, y, z, yaw = D['pose']; tw = np.array([x, y, z])
        pw = pb[keep] @ Rw.T + tw; d = d[keep]
        zrel = pw[:, 2] - tw[2]; band = (zrel > -1.0) & (zrel < 0.6); pw, d = pw[band], d[band]; pcs = pc[keep][band]
        EM.ElevationMapper.roll_to(S, x, y)
        var = (S.sigma0 + S.depth_k * d * d) ** 2 + (S.att_sigma * d) ** 2
        EM.ElevationMapper.fuse_world(S, pw, var, t); ncam += 1
        if veg is not None:
            t0 = time.perf_counter(); veg.sync(S.ox, S.oy)
            col = veg.colour_flags(D['color'], KC, pcs) if (a.colour and 'color' in D) else None
            tex = veg.texture_resid(depth, K, pcs) if a.texture else None
            veg.observe(S.h, Rw @ tbc + tw, pw, d, var, S.sigma0 + S.depth_k * d * d, t, col, tex); tobs.append(time.perf_counter() - t0)
    else:
        ps = D['xyz'].astype(np.float64)
        t = t  # (reverse leg: event stamp, not the file's); ps = ps[np.isfinite(ps).all(1)]
        rng = np.sqrt((ps * ps).sum(1)); ok = (rng > 0.30) & (rng < S.size / math.sqrt(2)); ps, rng = ps[ok], rng[ok]
        T = D['T_bs']; Rs = EM.quat_to_R(T[3], T[4], T[5], T[6]); ts = T[:3]
        pb = ps @ Rs.T + ts
        keep = ~((pb[:, 0] > -0.32) & (pb[:, 0] < 0.32) & (pb[:, 1] > -0.51) & (pb[:, 1] < 0.51))
        x, y, z, yaw = D['pose']; r, p = D['rp']; Rw = EM.rpy_to_R(r, p, yaw); tw = np.array([x, y, z])
        pw = pb[keep] @ Rw.T + tw; d = rng[keep]
        zrel = pw[:, 2] - tw[2]; band = (zrel > -1.0) & (zrel < 0.6); pw, d = pw[band], d[band]
        var = 0.02 ** 2 + (S.att_sigma * d) ** 2
        EM.ElevationMapper.roll_to(S, x, y)
        if a.zalign:
            dz = zalign(S, pw)
            if dz is not None:
                pw[:, 2] += dz; DZ.append(dz)
        EM.ElevationMapper.fuse_world(S, pw, var, t); ncl += 1
        if a.dump: DUMP.append(pw.astype(np.float32))
        if veg is not None and a.veg_clouds:
            t0 = time.perf_counter(); veg.sync(S.ox, S.oy)
            veg.observe(S.h, Rw @ ts + tw, pw, d, var, np.full(len(d), 0.02), t, **CLK); tobs.append(time.perf_counter() - t0)
    if veg is not None and (ncam + ncl) % 3 == 0:
        veg.support(S.h)
hs, extra = S.h, None
if veg is not None:
    hs, extra = veg.support(S.h)
gxm, gym, slope, step, rough, sup = EM.ElevationMapper.layers(S, hs)
out = dict(ox=S.ox, oy=S.oy, res=S.res, h=S.h, s=hs, step=step, slope=slope, rough=rough, robot=np.array(D['pose']))
if extra:
    for k in ('veg', 'veg_h', 'crr'):
        out[k] = np.asarray(extra[k])
if a.out:
    np.savez_compressed(a.out, **out)
if a.dump:
    np.save(a.dump, np.concatenate(DUMP))
print(f'zalign n {len(DZ)} dz p10/50/90 {np.percentile(DZ,[10,50,90]).round(3) if DZ else None}'); print(f'cam {ncam} clouds {ncl}, veg observe {1e3 * np.mean(tobs) if tobs else 0:.1f} ms, stats {veg.stats if veg else None}')
