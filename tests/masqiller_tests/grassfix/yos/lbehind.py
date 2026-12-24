import sys, os, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
import vegetation_layer as VL
src = open(os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/offline/lreplay.py')).read().replace("a = ap.parse_args()", "a = ap.parse_args(sys.argv[1:])")
g = {'__name__': 'x'}; exec(compile(src, 'lreplay', 'exec'), g)
veg, S = g['veg'], g['S']; P = veg.P
N = S.N; iy, ix = np.mgrid[0:N, 0:N]; x = S.ox + (ix + .5) * S.res; y = S.oy + (iy + .5) * S.res
rx = g['D']['pose'][0]; h = S.h; step = np.nan_to_num(g['step'])
for nm, reg in (('behind', (x > rx - 1.6) & (x < rx - 0.3)), ('ahead', (x > rx + 0.3) & (x < rx + 1.6))):
    m = np.isfinite(h) & reg & (abs(y) < 0.8) & (h > 0.05) & ~veg.porous & (step >= 0.05)
    print(nm, 'lethal elevated non-veg', m.sum(), 'porous in region', (reg & veg.porous & (abs(y) < 0.8)).sum())
    if m.sum():
        for k, mm in veg.dbg.items(): print(f'   {k:10s} {mm[m].mean():.2f}')
        thr = veg._thr(); ftop = veg.ntop / np.maximum(veg.ntot, 1e-9)
        spread = (h - veg.zlo) > thr
        tol_s = np.maximum(2 * P['veg_surface_tol'], thr * 0.5)
        nsim = sum(np.abs(np.roll(np.roll(h, dy, 0), dx, 1) - h) <= tol_s for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx)
        surf = (ftop >= P['veg_top_frac']) & (veg.ntot >= P['veg_surface_hits']) & (nsim >= 4)
        print('   spread', spread[m].mean().round(2), 'surf', surf[m].mean().round(2), 'h-zlo p50', np.median((h - veg.zlo)[m]).round(3), 'por_last', veg.por_last[m].mean().round(2), 'npass>0', (veg.npass[m] > 0.5).mean().round(2))
        print('   ftop p50', np.median(ftop[m]).round(2), 'ntot p50', np.median(veg.ntot[m]).round(1), 'nc_hi p50', np.median(veg.nc_hi[m]).round(1), 'nt_hi p50', np.median(veg.nt_hi[m]).round(1))
