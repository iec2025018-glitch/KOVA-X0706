#!/usr/bin/env python3
"""ydrive_prop.py <ydrive args, --liftcomp trace required>: read-only. grassfix/yos/ydrive.py (unchanged on disk) with the
wheels' proprioception added: at each camera frame VegetationLayer.on_wheels() gets the trace speed |v| as command and
body speed with a low wheel load (0.3), as terrain_proprioception reports while driving freely in grass. So the cells
the body drove over become STATE_OK, as in the live run (the plain replay never sets them). Prints SOLID lines: the
hidden-solid cells that were exempted (veg_solid_ok_exempt) per frame."""
import os, sys
import numpy as np
src = open(os.path.expanduser('~/swerve_metrics/masqiller_tests/grassfix/yos/ydrive.py')).read()
hook = """        # ---- evaluate at this pose
        if veg is not None and LT is not None:
            _i = min(int(np.searchsorted(TS[0], t)), len(TS[1]) - 1); _v = abs(float(TS[1][_i]['v']))
            _w = [dict(cmd_v=_v, load=0.3, torque=0.02, torque_saturated=False) for _ in range(4)]
            veg.on_wheels(t, (x, y, yaw), dict(wheels=_w, body=dict(vx=_v, pitch=0.0)))
"""
assert src.count('        # ---- evaluate at this pose\n') == 1
src = src.replace('        # ---- evaluate at this pose\n', hook, 1)
src = src.replace("        rows.append(dict(t=round(t, 2)",
                  "        if veg is not None and veg.stats.get('solid_ok_exempt'): print(f\"SOLID t {t:.1f} x {x:.2f} exempt {veg.stats['solid_ok_exempt']} kept {veg.stats.get('kept_solid')} ok_cells {int((veg.state == 2).sum())}\")\n"
                  "        rows.append(dict(t=round(t, 2)", 1)
cl = "            veg.sync(S.ox, S.oy); veg.observe(S.h, Rw @ ts + tw, pw, d, var, np.full(len(d), 0.02), t, **CLK)\n"
assert src.count(cl) == 1
src = src.replace(cl, cl + """            if LT is not None:   # wheels at the cloud rate too (2.5 Hz): the 1 Hz camera alone leaves footprint gaps
                _i = min(int(np.searchsorted(TS[0], t)), len(TS[1]) - 1); _v = abs(float(TS[1][_i]['v']))
                _w = [dict(cmd_v=_v, load=0.3, torque=0.02, torque_saturated=False) for _ in range(4)]
                veg.on_wheels(t, (x, y, yaw), dict(wheels=_w, body=dict(vx=_v, pitch=0.0)))
""", 1)
src = src.replace("inmem {veg.mem.get(gk)}')", "inmem {veg.mem.get(gk)} state {int(veg.state[by, bx])} s_ok {getattr(veg, \"s_ok\", np.full((1, 1), np.nan))[by, bx] if hasattr(veg, \"s_ok\") else float(\"nan\"):.3f}')", 1)
if os.environ.get('PROP_FORCE') == '1':
    # PROP_FORCE=1: what on_wheels does on 'confirmed', applied directly whenever the robot moves (the live mapper's
    # in_veg >= 0.5 gate rarely passes in this replay: the L2's blind ring leaves the cells under the robot unseen)
    src = src.replace("veg.on_wheels(t, (x, y, yaw), dict(wheels=_w, body=dict(vx=_v, pitch=0.0)))", "_force(veg, x, y, yaw, _v)")
    src = """def _force(veg, x, y, yaw, v):
    if v <= 0.05:
        return
    fp = veg.footprint(x, y, yaw); st = veg.state.reshape(-1)
    sel = fp[veg.porous.reshape(-1)[fp] & (st[fp] != 3)]; st[sel] = 2
    if hasattr(veg, 's_ok'):
        so = veg.s_ok.reshape(-1); so[sel] = np.fmin(so[sel], veg.s_last.reshape(-1)[sel])
""" + src
    src = src.replace("import argparse,", "import numpy as np\nimport argparse,", 1)
    src = src.replace("veg.stats.get('solid_ok_exempt')", "(veg.stats.get('solid_ok_exempt') or veg.stats.get('ok_cap'))", 1)
    src = src.replace("exempt {veg.stats['solid_ok_exempt']}", "exempt {veg.stats['solid_ok_exempt']} cap {veg.stats.get('ok_cap')}", 1)
sys.argv = [sys.argv[0]] + sys.argv[1:]
exec(compile(src, 'ydrive_prop', 'exec'), {'__name__': '__main__'})
