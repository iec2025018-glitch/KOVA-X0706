#!/usr/bin/env python3
"""blockdiag.py <rec> <idx_lo> <idx_hi> [--fwd]: read-only. For the live /elevation_map/cells snapshots lidar/cells_<i>.npz
(ltap.py, robot = x y z yaw) run reconfig_core.path_clearance along the REVERSE direction (default; --fwd: +x) with the
demo params (planning/demo/reconf_demo.yaml) and list the obstacle cells that set clear_m: body-frame u (along travel)
/ v, height above the fitted ground plane, step layer, top_z - z (vegetation above the support), veg flag, veg_h."""
import glob, inspect, math, os, sys
import numpy as np, yaml
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import reconfig_core as rc  # noqa: E402

src = inspect.getsource(rc.path_clearance).replace('def path_clearance(', 'def pc_dbg(')
src = src.replace("        out['v_cap'] = round(obstacle_vcap(P, out['clear_m']), 3)",
                  "        out['v_cap'] = round(obstacle_vcap(P, out['clear_m']), 3)\n"
                  "        out['_idx'] = np.where(win)[0][obst]; out['_above'] = above[obst] if 'above' in dir() else None")
g = dict(vars(rc)); exec(src, g); pc_dbg = g['pc_dbg']
rec, lo, hi = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); fwd = '--fwd' in sys.argv
P = dict(rc.DEFAULTS)
P.update(yaml.safe_load(open(os.path.expanduser('~/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml')))
         ['reconfig_policy']['ros__parameters'])
for i in range(lo, hi + 1):
    f = f'{rec}/lidar/cells_{i:03d}.npz'
    if not os.path.exists(f):
        continue
    D = dict(np.load(f)); rob = D.pop('robot'); cells = {k: np.asarray(v, float) for k, v in D.items()}
    pose = (rob[0], rob[1], rob[3]); hd = rob[3] + (0 if fwd else math.pi)
    o = pc_dbg(cells, pose, hd, P, 0.0)
    c, s = math.cos(hd), math.sin(hd); dx, dy = cells['x'] - pose[0], cells['y'] - pose[1]
    U, V = dx * c + dy * s, -dx * s + dy * c
    print(f"cells_{i:03d} x {rob[0]:.2f} clear {o['clear_m']} seen {o['seen']} along {o['along']} across {o['across']} "
          f"ground {o.get('ground_z')}")
    idx = o.get('_idx')
    if idx is None or not len(idx):
        continue
    ab = o.get('_above'); order = np.argsort(U[idx])
    nveg = int(np.sum(cells['veg'][idx] > 0.5))
    print(f"   obstacle cells {len(idx)} (veg-flagged {nveg}); nearest 8:")
    for j in order[:8]:
        k = idx[j]
        print(f"     odom ({cells['x'][k]:.2f},{cells['y'][k]:+.2f}) u {U[k]:.2f} v {V[k]:+.2f} above {ab[j] if ab is not None else float('nan'):.3f} "
              f"z {cells['z'][k]:.3f} step {cells['step_m'][k]:.3f} top-z {cells['top_z'][k] - cells['z'][k]:.3f} "
              f"veg {cells['veg'][k]:.0f} veg_h {cells['veg_h'][k]:.3f} rough {cells['rough_m'][k]:.3f} "
              f"grad {math.hypot(cells['grad_x'][k], cells['grad_y'][k]):.2f}")
