"""ydecide.py live <cells.npz> | replay <frames> [replay args]: run the reconfig decision (features, path_clearance,
vegetation_ahead, Policy.decide) on a live cells snapshot or on a replayed map; print reasons / flags / targets."""
import sys, os, math, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import reconfig_core as rc
mode = sys.argv[1]
if mode == 'live':
    D = dict(np.load(sys.argv[2])); rob = D.pop('robot'); cells = {k: np.asarray(v, float) for k, v in D.items()}
    pose = (rob[0], rob[1], rob[3])
else:
    off = os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/offline')
    sys.argv = [sys.argv[0]] + sys.argv[2:]
    src = open(off + '/replay.py').read().replace("a = ap.parse_args()", "a = ap.parse_args(sys.argv[1:])")
    g = {'__name__': 'x'}; exec(compile(src, 'replay', 'exec'), g)
    S = g['S']; N = S.N; iy, ix = np.mgrid[0:N, 0:N]
    x = S.ox + (ix + .5) * S.res; y = S.oy + (iy + .5) * S.res
    k = np.isfinite(S.h)
    cells = dict(x=x[k], y=y[k], z=g['hs'][k], step_m=g['step'][k], rough_m=g['rough'][k], slope_deg=g['slope'][k],
                 grad_x=g['gxm'][k], grad_y=g['gym'][k], variance=S.v[k], top_z=S.h[k])
    if g['extra']:
        for f in ('veg', 'veg_h', 'crr'): cells[f] = g['extra'][f][k]
    p = g['D']['pose']; pose = (p[0], p[1], p[3])
P = dict(rc.DEFAULTS); P['width_now'] = 0.0; P['travel_body'] = 0.0
heading = pose[2]
bins, _ = rc.features(cells, pose, heading, P)
clear = rc.path_clearance(cells, pose, heading, P, 0.0)
veg = rc.vegetation_ahead(cells, pose, heading, P, 0.0)
print('clear', {k: clear[k] for k in ('clear_m', 'seen')}, 'veg', veg)
for d in bins:
    if d['u'] < 0: continue
    z = {k: round(v, 3) for k, v in d.items() if k in ('step_m', 'hole_m', 'veg_shadow_m', 'veg_dip_m', 'gap_m', 'rough_m') and v and abs(v) > 0.019 and v != float('inf')}
    if z: print(' u', d['u'], z)
pol = rc.Policy(P)
st = dict(w=0.0, h=0.0, v=0.0, margin=None, worst_edge=None, roll_deg=0.0, pitch_deg=0.0, mu=None, slip_count=0, stuck=False,
          cmd={}, clear=clear, w_hint=None, pose=pose, heading=heading, t=100.0, pose_odom=pose, heading_odom=heading, veg=veg)
try:
    out = pol.decide(bins, st)
    print('DECIDE reasons', out.get('reasons'), ' flags', out.get('flags'), ' width', out.get('width'), ' height', out.get('height'), ' v', out.get('speed_limit'))
except Exception as e:
    import traceback; traceback.print_exc()
# obstacle cells of path_clearance (step >= obstacle_stop_h) inside the window
tb = 0.0; along, across = rc.footprint_extent(P, tb, 0.0)
dx, dy = cells['x'] - pose[0], cells['y'] - pose[1]; c, s = math.cos(heading), math.sin(heading)
u, v = dx * c + dy * s, -dx * s + dy * c
win = (u > along - 0.05) & (u < along + P['obstacle_check_m']) & (np.abs(v) < across)
ob = win & (np.nan_to_num(cells['step_m']) >= P['obstacle_stop_h'])
print('along', along, 'across', across, 'obst(step) cells', ob.sum())
for i in np.where(ob)[0][:12]:
    print(f'  u {u[i]:.2f} v {v[i]:.2f} z {cells["z"][i]:.3f} top {cells.get("top_z", cells["z"])[i]:.3f} step {cells["step_m"][i]:.3f} veg {cells.get("veg", np.zeros(len(u)))[i]}')
if mode != 'live':
    vg = g['veg']; Nn = S.N
    for i in np.where(ob)[0][:6]:
        cx = int((cells['x'][i] - S.ox) / S.res); cy = int((cells['y'][i] - S.oy) / S.res)
        q = {k: bool(m[cy, cx]) for k, m in vg.dbg.items()}
        print('  cell', cy, cx, q, 'nc', round(vg.nc_hi[cy, cx], 1), 'nv', round(vg.nv_hi[cy, cx], 1), 'nt', round(vg.nt_hi[cy, cx], 1), 'nr', round(vg.nr_hi[cy, cx], 1),
              'ntot', round(vg.ntot[cy, cx], 1), 'zlo', round(vg.zlo[cy, cx], 3), 'npass', round(vg.npass[cy, cx], 1), 'nlow', round(vg.nlow[cy, cx], 1))
        print('   nbr porous', vg.porous[cy-3:cy+4, cx-3:cx+4].astype(int).tolist())
        print('   nbr known ', np.isfinite(S.h[cy-3:cy+4, cx-3:cx+4]).astype(int).tolist())
