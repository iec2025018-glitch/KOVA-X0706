#!/usr/bin/env python3
"""Offline replay of recorded depth frames (drive.py record) through the elevation mapper's own fusion / layer code
(ElevationMapper methods called on a plain namespace) with and without the vegetation layer.
  replay.py <frames dir> [--veg 0|1] [--noise k] [--upto N] [--out file.npz]
Ground-truth pose (gz) is used, so the result isolates the perception (no localisation error)."""
import argparse, glob, math, os, sys, time, types
import numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
import elevation_mapper as EM                      # noqa: E402
import vegetation_layer as VL                      # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('frames'); ap.add_argument('--colour', type=int, default=1); ap.add_argument('--texture', type=int, default=1); ap.add_argument('--track', type=int, default=0); ap.add_argument('--veg', type=int, default=1); ap.add_argument('--noise', type=float, default=0.0)
ap.add_argument('--upto', type=int, default=10**9); ap.add_argument('--out', default='')
ap.add_argument('--set', nargs='*', default=[])
a = ap.parse_args()


def quat_R(w, x, y, z):
    return EM.quat_to_R(x, y, z, w)


S = types.SimpleNamespace(size=8.0, res=0.05, recenter=0.5, gate_sigma=3.0, gate_min=0.03, q_time=2e-6, last_t=None,
                          slope_win=7, rough_win=5, sigma0=0.003, depth_k=0.004, att_sigma=math.radians(0.15))
S.N = int(round(S.size / S.res)); S.h = np.full((S.N, S.N), np.nan); S.v = np.full((S.N, S.N), np.nan); S.ox = S.oy = None
params = {}
for kv in a.set:
    k, v = kv.split('='); params[k] = float(v)
veg = VL.VegetationLayer(S.N, S.res, params) if a.veg else None
files = sorted(glob.glob(a.frames + '/f*.npz'))[:a.upto]
rng = np.random.default_rng(0)
fc = 320 / np.tan(1.2043 / 2); KC = [fc, 0, 320, 0, fc, 240, 0, 0, 1]   # d435i_color 69 deg
tv = []
ts_ = []
for f in files:
    D = np.load(f)
    depth, K = D['depth'], D['K']
    if a.noise > 0:                               # on the whole image (the texture cue reads neighbour pixels)
        depth = depth.astype(np.float64)
        fin = np.isfinite(depth); d0 = np.where(fin, depth, 0.0)
        depth = np.where(fin, d0 + rng.normal(0, 1, depth.shape) * (0.003 + a.noise * d0 ** 2), depth)
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    H, W = depth.shape
    us, vs = np.arange(2, W, 4), np.arange(2, H, 4)
    uu, vv = np.meshgrid(us, vs)
    rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1).reshape(-1, 3)
    d = depth[np.ix_(vs, us)].reshape(-1).astype(np.float64)
    ok = np.isfinite(d) & (d > 0.25) & (d < 4.0)
    d = d[ok]; pc = rays[ok] * d[:, None]
    tb = D['T_bc']; Rbc = EM.quat_to_R(tb[3], tb[4], tb[5], tb[6]); tbc = tb[:3]
    pb = pc @ Rbc.T + tbc
    keep = ~((pb[:, 0] > -0.30) & (pb[:, 0] < 0.30) & (pb[:, 1] > -0.50) & (pb[:, 1] < 0.50))
    q = D['quat']; Rw = quat_R(*q); x, y, z, yaw = D['pose']
    tw = np.array([x, y, z])
    pw = pb[keep] @ Rw.T + tw; d = d[keep]
    zrel = pw[:, 2] - tw[2]; band = (zrel > -1.0) & (zrel < 0.6); pw, d = pw[band], d[band]; pcs = pc[keep][band]
    EM.ElevationMapper.roll_to(S, x, y)
    var = (S.sigma0 + S.depth_k * d * d) ** 2 + (S.att_sigma * d) ** 2
    t = float(D['stamp'])
    EM.ElevationMapper.fuse_world(S, pw, var, t)
    if veg is not None:
        t0 = time.perf_counter()
        veg.sync(S.ox, S.oy)
        col = veg.colour_flags(D['color'], KC, pcs) if (a.colour and 'color' in D) else None
        tex = veg.texture_resid(depth, K, pcs) if a.texture else None
        veg.observe(S.h, Rw @ tbc + tw, pw, d, var, S.sigma0 + S.depth_k * d * d, t, col, tex)
        tv.append(time.perf_counter() - t0)
        if len(tv) % 2 == 0:                      # publish cadence (4 Hz publish vs ~6 Hz fusion in the node)
            t1 = time.perf_counter(); _s, _ex = veg.support(S.h); ts_.append(time.perf_counter() - t1)
            if veg.stats['porous'] > 0 and a.track:
                _iy, _ix = np.nonzero(veg.porous); print(f'TRACK f {len(tv)} robot x {x:.2f} porous {veg.stats["porous"]} at x {S.ox + (_ix.min() + .5) * S.res:.2f}..{S.ox + (_ix.max() + .5) * S.res:.2f} y {S.oy + (_iy.min() + .5) * S.res:.2f}..{S.oy + (_iy.max() + .5) * S.res:.2f}')
# final layers (as publish())
known = np.isfinite(S.h)
hs, extra = S.h, None
t0 = time.perf_counter()
if veg is not None:
    s, extra = veg.support(S.h)
    hs = s
tsup = time.perf_counter() - t0
gxm, gym, slope, step, rough, sup = EM.ElevationMapper.layers(S, hs)
out = dict(ox=S.ox, oy=S.oy, res=S.res, h=S.h, s=hs, step=step, slope=slope, rough=rough, robot=np.array(D['pose']))
if extra:
    for k in ('veg', 'veg_h', 'crr'):
        e = np.full_like(S.h, np.nan); e[:] = extra[k]; out[k] = e
    out['zlo'], out['zfree'], out['nlow'], out['npass'] = veg.zlo, veg.zfree, veg.nlow, veg.npass
if a.out:
    np.savez_compressed(a.out, **out)
print(f'support periodic {1e3*np.mean(ts_) if ts_ else 0:.1f} ms (p90 {1e3*np.percentile(ts_,90) if ts_ else 0:.1f})'); print(f'{len(files)} frames, veg observe {1e3 * np.mean(tv) if tv else 0:.1f} ms/frame (max {1e3 * max(tv) if tv else 0:.1f}), support {1e3 * tsup:.1f} ms,'
      f' stats {veg.stats if veg else None}')
