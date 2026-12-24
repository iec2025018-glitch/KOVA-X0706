"""ydiag.py <frames> [replay args]: replay, then report which vegetation gate rejects the elevated cells ahead."""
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
h = S.h; known = np.isfinite(h); hs = g['hs']; step = np.nan_to_num(g['step'])
lane = known & (u > 0.25) & (u < 2.5) & (abs(v) < 0.8)
gnd = np.nanpercentile(h[lane], 30)
elev = lane & (h - gnd > 0.05)
thr = veg._thr(); ntot = veg.ntot; ftop = veg.ntop / np.maximum(ntot, 1e-9)
zf_ok = np.where(veg.npass >= .5, veg.zfree, np.nan); passed = np.isfinite(zf_ok); spread = (h - veg.zlo) > thr
nb_pass = VL._box_sum(passed, 3) - passed; nb_known = VL._box_sum(known, 3) - known
nbr_ok = (nb_known >= P['veg_nbr_known']) & (nb_pass >= P['veg_nopass_nbr'])
zlo5 = VL._win_pct(veg.zlo, 5, 30.0)
el = known & (ntot >= P['veg_core_hits']) & ~passed & (h - zlo5 > thr)
core = el & (VL._box_sum(el, 5) >= P['veg_core_min']); near_core = VL._box_sum(core, 3) > 0
nch = veg.nc_hi; colv = veg.nv_hi / np.maximum(nch, 1e-9)
C = dict(enough=ntot >= P['veg_min_hits'], ftop_lt=ftop < P['veg_top_frac'], passed=passed, spread=spread, nbr_ok=nbr_ok,
         evid=passed | (spread & nbr_ok), nlow=veg.nlow >= P['veg_min_evidence'], near_core=near_core,
         col_judged=nch >= P['veg_col_hits'], col_veg=(nch >= P['veg_col_hits']) & (colv >= 0.5), por=veg.porous)
print('elevated lane cells', elev.sum(), 'porous', (elev & veg.porous).sum(), 'lethal(step>=.05) in lane', (lane & (step >= .05)).sum())
for k, m in C.items(): print(f'  {k:10s} {np.mean(m[elev]):.2f}')
print('  colour share hi p10/50/90', np.nanpercentile(np.where(nch >= 1, colv, np.nan)[elev], [10, 50, 90]).round(2), 'nc_hi p50', np.median(nch[elev]).round(1))
print('  ntot p50', np.median(ntot[elev]).round(1), 'h-gnd p50/p90', np.percentile((h - gnd)[elev], [50, 90]).round(3))
np.savez(os.environ.get('YD_OUT', '/tmp/claude-1000/s/866732605056/scratchpad/ydiag.npz'), u=u, v=v, h=h, s=hs, step=step, por=veg.porous, lane=lane, elev=elev, core=core, colv=colv, nch=nch, passed=passed)
