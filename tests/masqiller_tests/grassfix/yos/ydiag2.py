import sys, os, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
import vegetation_layer as VL
off = os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/offline')
src = open(off + '/replay.py').read().replace("a = ap.parse_args()", "a = ap.parse_args(sys.argv[1:])")
g = {'__name__': 'x'}; exec(compile(src, 'replay', 'exec'), g)
veg, S, P = g['veg'], g['S'], g['veg'].P
N = S.N; iy, ix = np.mgrid[0:N, 0:N]; x = S.ox + (ix + .5) * S.res; y = S.oy + (iy + .5) * S.res
rx, ry, rz, yaw = g['D']['pose']; c, s_ = np.cos(yaw), np.sin(yaw)
u = (x - rx) * c + (y - ry) * s_; v = -(x - rx) * s_ + (y - ry) * c
h = S.h; known = np.isfinite(h); step = np.nan_to_num(g['step'])
lane = known & (u > 0.25) & (u < 2.5) & (abs(v) < 0.8)
leth = lane & (step >= .05) & ~veg.porous
thr = veg._thr(); ntot = veg.ntot; ftop = veg.ntop / np.maximum(ntot, 1e-9)
tol_s = np.maximum(2 * P['veg_surface_tol'], thr * 0.5)
nsim = sum(np.abs(np.roll(np.roll(h, dy, 0), dx, 1) - h) <= tol_s for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx)
surf = (ftop >= P['veg_top_frac']) & (ntot >= P['veg_surface_hits']) & (nsim >= 4)
zlo5 = VL._win_pct(veg.zlo, 5, 30.0); up = known & (h - zlo5 > thr)
body = surf & up; near_body = VL._box_sum(body, 3) > 0
nt = veg.nt_hi; tex = (nt >= P['veg_tex_hits']) & (veg.nr_hi >= P['veg_tex_min'] * nt)
colveg = (veg.nc_hi >= P['veg_col_hits']) & (veg.nv_hi >= P['veg_col_conf'] * veg.nc_hi)
enough = known & (ntot >= P['veg_min_hits'])
for k, m in dict(enough=enough, up=up, colveg=colveg, tex=tex, surf=surf, near_body=near_body, ftop_hi=ftop >= .5, nsim4=nsim >= 4).items():
    print(f'{k:10s} {m[leth].mean():.2f}')
print('ftop p50', np.median(ftop[leth]).round(2), 'nsim p50', np.median(nsim[leth]))
