#!/usr/bin/env python3
"""Full tier: A7 static tip angle, narrow track, lift 0, side slope (roll_right): ../a7/tilt_test.py unchanged
(runtime gravity sweep in a7/world_nw.sdf), run inside ../harness_yos.sh. Reference: a7/a7_results.json (sim 31.25 deg)
and the spring-aware analytic model in a7/cog_analytic.json (31.7 deg)."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rlib import TESTS, emit, guard_env, run_script  # noqa: E402

guard_env()
A7 = os.path.join(TESTS, 'a7')
an = json.load(open(os.path.join(A7, 'cog_analytic.json')))
pred = next(r['analytic']['roll_right']['sprung_edge'] for r in an['rows']
            if abs(r['ride_height']) < 1e-6 and abs(r['width_offset'] + 0.12) < 1e-6)
out = os.path.join(os.environ.get('REGRESS_RUN_DIR', '/tmp'), 'a7_tip.json')
rc, txt, rep = run_script([sys.executable, os.path.join(A7, 'tilt_test.py')], timeout=1500,
                          env=dict(WIDTH='-0.12', CASES='roll_right', HEIGHTS='0.0', OUT=out, RATE='0.3',
                                   PRED=json.dumps({'roll_right@0.0': pred})))
tips = (rep or {}).get('tips') or []
tip = tips[0][2] if tips else None
emit('tip.narrow_h0_roll_right_deg', tip, f"tilt_test reason {tips[0][3] if tips else txt[-200:]}; analytic (springs) {pred:.2f} deg", 'deg')
emit('tip.narrow_h0_vs_analytic_deg', None if tip is None else tip - pred, 'sim - spring-aware analytic (A7 gate 2 deg)', 'deg')
os._exit(0)
