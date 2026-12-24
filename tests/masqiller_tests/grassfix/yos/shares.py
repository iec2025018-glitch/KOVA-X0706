"""shares.py <frames> <mode yos|rec3> [replay args]: texture / colour share distributions of elevated cells."""
import sys, os, json, numpy as np
off = os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/offline')
mode = sys.argv.pop(2)
src = open(off + '/replay.py').read().replace("a = ap.parse_args()", "a = ap.parse_args(sys.argv[1:])")
g = {'__name__': 'x'}; exec(compile(src, 'replay', 'exec'), g)
veg, S = g['veg'], g['S']
N = S.N; iy, ix = np.mgrid[0:N, 0:N]; x = S.ox + (ix + .5) * S.res; y = S.oy + (iy + .5) * S.res
h = S.h; known = np.isfinite(h)
ts = veg.nr_hi / np.maximum(veg.nt_hi, 1e-9); cs = veg.nv_hi / np.maximum(veg.nc_hi, 1e-9)
def rep(name, m):
    m = m & known & (veg.nt_hi >= 3)
    if m.sum() == 0: print(name, 'none'); return
    print(f'{name:16s} n {m.sum():4d} tex p10/25/50/75 {np.percentile(ts[m],[10,25,50,75]).round(2)}  col p50 {np.median(cs[m]):.2f}')
if mode == 'yos':
    rx, ry, rz, yaw = g['D']['pose']; c, s_ = np.cos(yaw), np.sin(yaw)
    u = (x - rx) * c + (y - ry) * s_; v = -(x - rx) * s_ + (y - ry) * c
    lane = known & (u > 0.25) & (u < 2.5) & (abs(v) < 0.8)
    gnd = np.nanpercentile(h[lane], 30)
    rep('yos elevated', lane & (h - gnd > 0.05))
    rep('yos ground', lane & (h - gnd < 0.02))
else:
    for o in json.load(open(os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/solids3.json'))):
        if o['kind'] != 'box': continue
        m = (abs(x - o['x']) <= o['hx'] + 0.05) & (abs(y - o['y']) <= o['hy'] + 0.05) & (h > 0.05)
        rep(o['name'], m)
    gr = (x > 2.6) & (x < 5.6) & (abs(y) < 0.5) & (h > 0.05)
    rep('grass elevated', gr)
