#!/usr/bin/env python3
"""Check that config/masqiller_shared.yaml still equals the built-in defaults of the masqiller_description nodes.

In simulation swerve_sim_env/spawn_masqiller.launch.py starts swerve_driver / swerve_odometry / corner_leveler
with their defaults; on the real robot bringup.launch.py passes masqiller_shared.yaml. They must agree.
"""
import os
import re
import sys

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

shared = yaml.safe_load(open(os.path.join(get_package_share_directory('masqiller_bringup'), 'config',
                                          'masqiller_shared.yaml')))['/**']['ros__parameters']
bad = 0
for script in ('swerve_driver.py', 'swerve_odometry.py', 'corner_leveler.py'):
    src = open(os.path.join(get_package_prefix('masqiller_description'), 'lib', 'masqiller_description', script)).read()
    for name, default in re.findall(r"declare_parameter\('(\w+)',\s*([^)]+)\)", src):
        if name not in shared:
            continue
        try:
            d = yaml.safe_load(default)
        except yaml.YAMLError:
            continue
        ok = d == shared[name] or (isinstance(d, (int, float)) and abs(float(d) - float(shared[name])) < 1e-9)
        print(f"{'ok  ' if ok else 'DIFF'} {script:20s} {name:18s} default {d!r:12} shared {shared[name]!r}")
        bad += not ok
print('RESULT:', 'consistent' if not bad else f'{bad} differences')
sys.exit(1 if bad else 0)
