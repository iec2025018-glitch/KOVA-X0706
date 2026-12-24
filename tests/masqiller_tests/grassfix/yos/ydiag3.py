import sys, os, numpy as np
off = os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/offline')
src = open(off + '/replay.py').read().replace("a = ap.parse_args()", "a = ap.parse_args(sys.argv[1:])")
g = {'__name__': 'x'}; exec(compile(src, 'replay', 'exec'), g)
veg, S = g['veg'], g['S']
N = S.N; iy, ix = np.mgrid[0:N, 0:N]; x = S.ox + (ix + .5) * S.res; y = S.oy + (iy + .5) * S.res
rx, ry, rz, yaw = g['D']['pose']; c, s_ = np.cos(yaw), np.sin(yaw)
u = (x - rx) * c + (y - ry) * s_; v = -(x - rx) * s_ + (y - ry) * c
h = S.h; known = np.isfinite(h); step = np.nan_to_num(g['step'])
lane = known & (u > 0.25) & (u < 2.5) & (abs(v) < 0.8)
leth = lane & (step >= .05) & ~veg.porous
print('lethal nonpor', leth.sum())
for k, m in veg.dbg.items(): print(f'{k:10s} {m[leth].mean():.2f}')
