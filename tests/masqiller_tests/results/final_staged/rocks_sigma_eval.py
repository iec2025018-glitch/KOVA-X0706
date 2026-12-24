#!/usr/bin/env python3
"""rocks_sigma_eval.py: live path_clearance vs the staged sigma-discounted copy on the rocks_margin_offline.py maps
(variance layer = sigma^2, as the mapper's variance layer would report for that noise)."""
import os, sys, math, importlib.util
import numpy as np
H = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/risk_suite'))
import rocks_margin_offline as ro  # noqa: E402  (imports the live reconfig_core as rc)
spec = importlib.util.spec_from_file_location('rc_staged', os.path.join(H, 'reconfig_core_rocks_sigma.py'))
st = importlib.util.module_from_spec(spec); spec.loader.exec_module(st)
N = 60
print('rock_mm sigma_mm  live_blocked  staged_blocked')
for sigma in (0.005, 0.010, 0.015):
    for h in (0.090, 0.100, 0.105, 0.110, 0.115, 0.120, 0.130, 0.140):
        rng = np.random.default_rng(1); bl = bs = 0
        for _ in range(N):
            c = ro.cellmap(h, sigma, rng); c['variance'] = np.full(c['z'].size, sigma * sigma)
            bl += math.isfinite(ro.rc.path_clearance(c, (0.0, 0.0, 0.0), 0.0, dict(ro.rc.DEFAULTS))['clear_m'])
            bs += math.isfinite(st.path_clearance(c, (0.0, 0.0, 0.0), 0.0, dict(st.DEFAULTS))['clear_m'])
        print(f'{h*1000:6.0f} {sigma*1000:6.1f}   {bl:3d}/{N}        {bs:3d}/{N}')
