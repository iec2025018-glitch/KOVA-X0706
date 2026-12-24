"""gapdiag.py <rec> <x_lo> <x_hi> [w_mm]: on the live cells snapshots (lidar/) with the robot reversing at x in [lo, hi],
run features / path_clearance (travel = reverse) and list the gap bins and their passage-wall cells (veg flag, top - support)."""
import sys, os, glob, math, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import reconfig_core as rc
rec, lo, hi = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); wmm = float(sys.argv[4]) if len(sys.argv) > 4 else 476
P = dict(rc.DEFAULTS); P['travel_body'] = math.pi; w = (wmm - 476) / 2e3; P['width_now'] = w
xmax = -1e9
for f in sorted(glob.glob(rec + '/lidar/cells_*.npz')):
    D = dict(np.load(f)); rob = D.pop('robot'); xmax = max(xmax, rob[0])
    if not (lo <= rob[0] <= hi and rob[0] < xmax - 0.5): continue
    cells = {k: np.asarray(v, float) for k, v in D.items()}
    pose = (rob[0], rob[1], rob[3]); hd = rob[3] + math.pi
    bins, _ = rc.features(cells, pose, hd, P); cl = rc.path_clearance(cells, pose, hd, P, w)
    c, s = math.cos(hd), math.sin(hd); U = (cells['x'] - pose[0]) * c + (cells['y'] - pose[1]) * s; V = -(cells['x'] - pose[0]) * s + (cells['y'] - pose[1]) * c
    gb = [d for d in bins if math.isfinite(d.get('gap_m', float('inf'))) and d['gap_m'] < 2 * (P['half_body_home'] + 0.10) + 0.1]
    print(f'{os.path.basename(f)} x {rob[0]:.2f} clear {cl.get("clear_m")} passage {cl.get("passage_cells")} gap bins {[(round(d["u"],2), round(d["gap_m"],3)) for d in gb]}')
    for d in gb[:3]:
        g = d.get('ground', 0.0); m = (np.abs(U - d['u']) <= P['bin'] / 2) & (np.abs(V) > P['belly_half_width'] + P['wheel_band']) & (np.abs(V) < P['gap_search']) & (cells['z'] - g > P['obstacle_h'])
        for i in np.where(m)[0][:8]:
            print(f'    wall u {U[i]:.2f} v {V[i]:+.2f} z-g {cells["z"][i]-g:.3f} top-z {cells["top_z"][i]-cells["z"][i]:.3f} veg {cells["veg"][i]:.0f} veg_h {cells["veg_h"][i]:.3f} step {cells["step_m"][i]:.3f}')
