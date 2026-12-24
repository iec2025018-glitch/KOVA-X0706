#!/usr/bin/env python3
"""ydrive.py <rec dir> [--mods dir] [--set k=v ...] [--zcam live|0] [--every 1]: replay a full-history Y2b recording
(rec_y2b.sh: cam/frames, lidar/clouds, cam/cells_*) through the mapper fusion + vegetation layer of <mods> and, at each
camera frame, run path_clearance / features / Policy.decide at the recorded pose (travel = body +x). Prints the first
path_blocked x, flag counts, and writes <out>.csv.  Camera pose z follows the live map's ground under the robot
(--zcam live, from the cells snapshots) so slopes stay consistent; clouds are z-aligned to the map (cloud_zalign)."""
import argparse, glob, math, os, sys, types, csv, inspect, collections
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('rec'); ap.add_argument('--mods', default=os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
ap.add_argument('--set', nargs='*', default=[]); ap.add_argument('--zcam', default='live'); ap.add_argument('--out', default='')
ap.add_argument('--veg', type=int, default=1); ap.add_argument('--xmax', type=float, default=1e9); ap.add_argument('--rset', nargs='*', default=[]); ap.add_argument('--dump', type=int, default=0)
ap.add_argument('--probe', nargs='*', default=[], help='x,y odom cells to trace per camera frame')
ap.add_argument('--zmax', type=float, default=0.0, help='cloud_zalign_max: |dz| above it is not applied (0: off)')
ap.add_argument('--zbase', type=float, default=0.0, help='cloud_zalign_base_gain: each applied cloud dz is added to the base z (camera + L2 pose z)')
ap.add_argument('--zbase_db', type=float, default=0.0, help='deadband on the base-z feed: only the part of |dz| beyond it moves the base z')
ap.add_argument('--zbase_veg_max', type=float, default=1.0, help='guard: no base-z feed when the share of vegetation cells among the matched flat cells exceeds it')
ap.add_argument('--liftcomp', default='', help='reconf_trace.csv: add the mean lift (h1..h4 mm) at the frame stamp to the sensor height (elevation_mapper lift_compensation)')
a = ap.parse_args()
sys.path.insert(0, a.mods); sys.path.insert(1, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import elevation_mapper as EM, vegetation_layer as VL, reconfig_core as rc  # noqa: E401,E402
def num(v):
    try: return float(v)
    except ValueError: return v
params = {k: num(v) for k, v in (kv.split('=') for kv in a.set)}
rparams = {k: num(v) for k, v in (kv.split('=') for kv in a.rset)}
S = types.SimpleNamespace(size=8.0, res=0.05, recenter=0.5, gate_sigma=3.0, gate_min=0.03, q_time=2e-6, last_t=None,
                          slope_win=7, rough_win=5, sigma0=0.003, depth_k=0.004, att_sigma=math.radians(0.15))
S.N = int(round(S.size / S.res)); S.h = np.full((S.N, S.N), np.nan); S.v = np.full((S.N, S.N), np.nan); S.ox = S.oy = None
veg = VL.VegetationLayer(S.N, S.res, params) if a.veg else None
CLK = {'cloud': True} if veg is not None and 'cloud' in inspect.signature(veg.observe).parameters else {}
fc = 320 / np.tan(1.2043 / 2); KC = [fc, 0, 320, 0, fc, 240, 0, 0, 1]
# live ground under the robot (for the camera pose z)
gt = []
for f in sorted(glob.glob(a.rec + '/cam/cells_*.npz')) + sorted(glob.glob(a.rec + '/lidar/cells_*.npz')):
    D = np.load(f); r = D['robot']; d2 = (D['x'] - r[0]) ** 2 + (D['y'] - r[1]) ** 2
    m = (d2 < 0.36) & (np.nan_to_num(D['step_m']) < 0.02) & ((D['veg'] < 1) if 'veg' in D else True)
    if m.sum() > 10: gt.append((float(r[0]), float(r[1]), float(np.median(D['z'][m]))))
gt = np.array(sorted(gt))
def zlive(x):
    return float(np.interp(x, gt[:, 0], gt[:, 2]) - gt[0, 2]) if a.zcam == 'live' and len(gt) else 0.0
ev = []
for f in sorted(glob.glob(a.rec + '/cam/frames/f*.npz')):
    D = np.load(f)
    if 'stamp' in D and 'color' in D: ev.append((float(D['stamp']), 'cam', f))
last = -1e9
for f in sorted(glob.glob(a.rec + '/lidar/clouds/c*.npz')):
    t = float(np.load(f)['stamp'])
    if t - last >= 0.2 - 1e-3: ev.append((t, 'cloud', f)); last = t
ev.sort()
DZS = []; VS = [0.0]; ZB = [0.0]; ZLOG = []
def zalign(pw, flat_tol=0.02, gate=0.15, min_cells=30):
    ix = np.floor((pw[:, 0] - S.ox) / S.res).astype(np.int64); iy = np.floor((pw[:, 1] - S.oy) / S.res).astype(np.int64)
    ok = (ix >= 0) & (ix < S.N) & (iy >= 0) & (iy < S.N); f = iy[ok] * S.N + ix[ok]; z = pw[ok, 2]
    NN = S.N * S.N; zmx = np.full(NN, -np.inf); zmn = np.full(NN, np.inf)
    np.maximum.at(zmx, f, z); np.minimum.at(zmn, f, z); cnt = np.bincount(f, minlength=NN)
    h = S.h.reshape(-1); c = np.nonzero((cnt >= 2) & (zmx - zmn < flat_tol) & np.isfinite(h))[0]
    d = h[c] - zmx[c]; g_ = np.abs(d) < gate; d = d[g_]; c = c[g_]
    VS[0] = float(veg.porous.reshape(-1)[c].mean()) if veg is not None and len(c) else 0.0
    if len(d) < min_cells: return None
    dz = float(np.median(d)); DZS.append(dz)
    return None if a.zmax > 0 and abs(dz) > a.zmax else dz
P = dict(rc.DEFAULTS); P.update(rparams); P['travel_body'] = 0.0; P['width_now'] = 0.0
pol = rc.Policy(P)
LT = None
if a.liftcomp:
    _r = list(csv.DictReader(open(a.liftcomp)))
    LT = (np.array([float(q['t']) for q in _r]), np.array([sum(float(q[k]) for k in ('h1', 'h2', 'h3', 'h4')) / 4e3 for q in _r]))
TX = None
if a.liftcomp:     # travel direction from the trace: x decreasing (yaw ~0, leg 2 reverses) -> heading yaw + pi
    TX = (np.array([float(q['t']) for q in _r]), np.array([float(q['x']) for q in _r]), np.array([float(q['yaw']) for q in _r]))
TS = None
if a.liftcomp:     # live width / lift state for the policy (st w, h, lift lean) from the trace
    TS = (np.array([float(q['t']) for q in _r]), [q for q in _r])
def tstate(t):
    if TS is None: return 0.0, 0.0, [0.0] * 4
    i = min(int(np.searchsorted(TS[0], t)), len(TS[1]) - 1); q = TS[1][i]
    ls = [float(q[k]) / 1e3 for k in ('h1', 'h2', 'h3', 'h4')]
    return (float(q['width_mm']) - 476.0) / 2e3, min(ls), ls
T_REV = None
if TX is not None:   # leg 2 (reverse) starts at the far end: the trace's max x; from then on the commanded travel is reverse
    T_REV = float(TX[0][int(np.argmax(TX[1]))])
def travel(t, yaw):
    if TX is None: return 0.0
    return math.pi if t > T_REV + 0.5 else 0.0
def lift(t):
    return float(np.interp(t, LT[0], LT[1])) if LT is not None else 0.0
rows = []; first_block = None; fl = collections.Counter(); nblk = 0
for t, kind, f in ev:
    D = np.load(f)
    if kind == 'cam':
        x, y, _, yaw = D['pose']
        if x > a.xmax: break
        depth, K = D['depth'], D['K']; fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        H, W = depth.shape; us, vs = np.arange(2, W, 4), np.arange(2, H, 4); uu, vv = np.meshgrid(us, vs)
        rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1).reshape(-1, 3)
        d = depth[np.ix_(vs, us)].reshape(-1).astype(np.float64)
        ok = np.isfinite(d) & (d > 0.25) & (d < 4.0); d = d[ok]; pc = rays[ok] * d[:, None]
        tb = D['T_bc']; Rbc = EM.quat_to_R(tb[3], tb[4], tb[5], tb[6]); tbc = tb[:3] + np.array([0.0, 0.0, lift(t)])
        pb = pc @ Rbc.T + tbc
        keep = ~((pb[:, 0] > -0.30) & (pb[:, 0] < 0.30) & (pb[:, 1] > -0.50) & (pb[:, 1] < 0.50))
        q = D['quat']; Rw = EM.quat_to_R(q[1], q[2], q[3], q[0]); tw = np.array([x, y, zlive(x) + ZB[0]])
        pw = pb[keep] @ Rw.T + tw; d = d[keep]
        zrel = pw[:, 2] - tw[2]; band = (zrel > -1.0) & (zrel < 0.6); pw, d = pw[band], d[band]; pcs = pc[keep][band]
        EM.ElevationMapper.roll_to(S, x, y)
        var = (S.sigma0 + S.depth_k * d * d) ** 2 + (S.att_sigma * d) ** 2
        EM.ElevationMapper.fuse_world(S, pw, var, t)
        if veg is not None:
            veg.sync(S.ox, S.oy)
            col = veg.colour_flags(D['color'], KC, pcs)
            tex = veg.texture_resid(depth, K, pcs) if hasattr(veg, 'texture_resid') else None
            if tex is not None:
                veg.observe(S.h, Rw @ tbc + tw, pw, d, var, S.sigma0 + S.depth_k * d * d, t, col, tex)
            else:
                veg.observe(S.h, Rw @ tbc + tw, pw, d, var, S.sigma0 + S.depth_k * d * d, t, col)
        # ---- evaluate at this pose
        hs, extra = (veg.support(S.h) if veg is not None else (S.h, None))
        gxm, gym, slope, step, rough, _ = EM.ElevationMapper.layers(S, hs)
        N = S.N; iy_, ix_ = np.mgrid[0:N, 0:N]; k = np.isfinite(S.h)
        cells = dict(x=(S.ox + (ix_ + .5) * S.res)[k], y=(S.oy + (iy_ + .5) * S.res)[k], z=hs[k], step_m=step[k], rough_m=rough[k],
                     slope_deg=slope[k], grad_x=gxm[k], grad_y=gym[k], variance=S.v[k], top_z=S.h[k])
        if extra:
            for fn in ('veg', 'veg_h', 'crr'): cells[fn] = np.asarray(extra[fn])[k]
        for pr in a.probe:
            px, py = map(float, pr.split(',')); bx = int((px - S.ox) / S.res); by = int((py - S.oy) / S.res)
            if 0 <= bx < S.N and 0 <= by < S.N:
                gk = (int(round(veg.ox / veg.res)) + bx, int(round(veg.oy / veg.res)) + by)
                print(f'PROBE {pr} t {t:.1f} rx {x:.2f} h {S.h[by, bx]:.3f} s {hs[by, bx]:.3f} por {int(veg.por_last[by, bx]) if veg.por_last is not None else -1} '
                      f'ntot {veg.ntot[by, bx]:.1f} nc {veg.nc_hi[by, bx]:.1f} nv {veg.nv_hi[by, bx]:.1f} zlo {veg.zlo[by, bx]:.3f} npass {veg.npass[by, bx]:.1f} '
                      f'ftop {veg.ntop[by, bx] / max(veg.ntot[by, bx], 1e-9):.2f} nlow {veg.nlow[by, bx]:.1f} zfree {veg.zfree[by, bx]:.3f} ms {veg.mem_s[by, bx]:.3f} mt {veg.mem_top[by, bx]:.3f} inmem {veg.mem.get(gk)}')
            else:
                print(f'PROBE {pr} t {t:.1f} rx {x:.2f} out of map')
        pose = (x, y, yaw); tbd = travel(t, yaw); P['travel_body'] = tbd; pol.P['travel_body'] = tbd
        w_m, h_m, ls_ = tstate(t); P['width_now'] = w_m
        hd = math.atan2(math.sin(yaw + tbd), math.cos(yaw + tbd))
        bins, _ = rc.features(cells, pose, hd, P); cl = rc.path_clearance(cells, pose, hd, P, w_m)
        vg = rc.vegetation_ahead(cells, pose, hd, P, w_m)
        st = dict(w=w_m, h=h_m, v=0.15, margin=None, worst_edge=None, roll_deg=0.0, pitch_deg=0.0, mu=None, slip_count=0,
                  stuck=False, cmd={}, clear=cl, w_hint=None, pose=pose, heading=hd, t=t, pose_odom=pose, heading_odom=yaw, veg=vg)
        if TS is not None:
            hx_, hy_ = P['half_wheelbase'], P['half_track_home'] + w_m
            st['lift_pitch_deg'] = math.degrees(math.atan((ls_[0] + ls_[1] - ls_[2] - ls_[3]) / 2 / (2 * hx_)))
            st['lift_roll_deg'] = math.degrees(math.atan((ls_[0] + ls_[2] - ls_[1] - ls_[3]) / 2 / (2 * hy_)))
            st['lift_spread'] = max(ls_) - min(ls_)
        out = pol.decide(bins, st)
        blk = 'path_blocked' in out['flags']
        for q_ in out['flags']: fl[q_] += 1
        nblk += blk
        if blk and first_block is None: first_block = (round(t, 1), round(x, 2))
        if blk and a.dump:
            al, ac = rc.footprint_extent(P, tbd, 0.0); c_, s_ = math.cos(hd), math.sin(hd)
            U = (cells['x'] - x) * c_ + (cells['y'] - y) * s_; V = -(cells['x'] - x) * s_ + (cells['y'] - y) * c_
            ob = (U > al - 0.05) & (U < al + P['obstacle_check_m']) & (np.abs(V) < ac) & (np.nan_to_num(cells['step_m']) >= P['obstacle_stop_h'])
            print(f'BLOCK t {t:.1f} x {x:.2f} tb {tbd:.2f} clear {cl.get("clear_m")} ground {cl.get("ground_z")} passage {cl.get("passage_cells")} reasons {"|".join(out["reasons"])} obst cells {int(ob.sum())}')
            for i in np.where(ob)[0][:6]:
                cx_ = int((cells['x'][i] - S.ox) / S.res); cy_ = int((cells['y'][i] - S.oy) / S.res)
                dd = {kk: int(mm[cy_, cx_]) for kk, mm in getattr(veg, 'dbg', {}).items()} if veg is not None else {}
                print(f'   u {U[i]:.2f} v {V[i]:+.2f} z {cells["z"][i]:.3f} step {cells["step_m"][i]:.3f} veg {cells.get("veg", np.zeros(1))[i] if "veg" in cells else -1:.0f}'
                      f' nc {veg.nc_hi[cy_, cx_]:.1f} nv {veg.nv_hi[cy_, cx_]:.1f} nt {veg.nt_hi[cy_, cx_]:.1f} nr {veg.nr_hi[cy_, cx_]:.1f} ntot {veg.ntot[cy_, cx_]:.1f} zlo {veg.zlo[cy_, cx_]:.3f} npass {veg.npass[cy_, cx_]:.1f} ms {veg.mem_s[cy_, cx_]:.3f} mt {veg.mem_top[cy_, cx_]:.3f} wx {cells['x'][i]:.2f} wy {cells['y'][i]:.2f} {dd}')
        rows.append(dict(t=round(t, 2), x=round(x, 3), tb=round(tbd, 2), clear=cl.get('clear_m'), ground=cl.get('ground_z'), blocked=int(blk),
                         passage=cl.get('passage_cells'), flags='|'.join(out['flags']), reasons='|'.join(out['reasons']), h=out['height'], w=out['width'], veg_n=vg.get('n')))
    else:
        ps = D['xyz'].astype(np.float64); ps = ps[np.isfinite(ps).all(1)]
        rng = np.sqrt((ps * ps).sum(1)); ok = (rng > 0.30) & (rng < S.size / math.sqrt(2)); ps, rng = ps[ok], rng[ok]
        T = D['T_bs']; Rs = EM.quat_to_R(T[3], T[4], T[5], T[6]); ts = T[:3] + np.array([0.0, 0.0, lift(t)])
        pb = ps @ Rs.T + ts
        keep = ~((pb[:, 0] > -0.32) & (pb[:, 0] < 0.32) & (pb[:, 1] > -0.40) & (pb[:, 1] < 0.40))
        x, y, z, yaw = D['pose']
        if x > a.xmax: break
        r, p = D['rp']; Rw = EM.rpy_to_R(r, p, yaw); tw = np.array([x, y, zlive(x) + ZB[0]])
        pw = pb[keep] @ Rw.T + tw; d = rng[keep]
        zrel = pw[:, 2] - tw[2]; band = (zrel > -1.0) & (zrel < 0.6); pw, d = pw[band], d[band]
        var = 0.02 ** 2 + (S.att_sigma * d) ** 2
        if S.ox is None: continue
        EM.ElevationMapper.roll_to(S, x, y)
        if veg is not None: veg.sync(S.ox, S.oy)
        dz = zalign(pw)
        if dz is not None:
            pw[:, 2] += dz
            if VS[0] <= a.zbase_veg_max: ZB[0] += a.zbase * math.copysign(max(abs(dz) - a.zbase_db, 0.0), dz)
        ZLOG.append((round(t, 1), round(x, 2), None if dz is None else round(dz, 4), round(VS[0], 2), round(ZB[0], 4)))
        EM.ElevationMapper.fuse_world(S, pw, var, t)
        if veg is not None:
            veg.sync(S.ox, S.oy); veg.observe(S.h, Rw @ ts + tw, pw, d, var, np.full(len(d), 0.02), t, **CLK)
xs = [r_['x'] for r_ in rows]
print(f'mods {a.mods} set {params} rset {rparams}: frames {len(rows)} x {min(xs):.2f}..{max(xs):.2f}  first path_blocked {first_block}  blocked frames {nblk}')
print('  flags', dict(fl.most_common(8)))
if a.zbase: print('  base z: min %.3f max %.3f end %.3f; veg share of matched cells median %.2f' % (min(q[4] for q in ZLOG), max(q[4] for q in ZLOG), ZB[0], float(np.median([q[3] for q in ZLOG]))))
if DZS: print('  cloud_dz raw min %.3f median %.3f max %.3f, |dz|>zmax %d of %d' % (min(DZS), float(np.median(DZS)), max(DZS), sum(abs(q) > a.zmax for q in DZS) if a.zmax > 0 else 0, len(DZS)))
if a.out:
    np.save(a.out + '.zlog.npy', np.array([[q[0], q[1], np.nan if q[2] is None else q[2], q[3], q[4]] for q in ZLOG]))
    with open(a.out, 'w', newline='') as fo:
        w = csv.DictWriter(fo, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
