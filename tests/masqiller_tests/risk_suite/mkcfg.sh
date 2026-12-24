#!/bin/bash
# mkcfg.sh <soc> <out>: copy of the CURRENT package motor_model.yaml with battery.initial_soc = <soc> (low-battery cases)
python3 - "$1" "$2" <<'PY'
import sys, re
src = open(__import__('os').path.expanduser('~/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml')).read()
out, n = re.subn(r'(\n  initial_soc:\s*)[0-9.]+', r'\g<1>' + sys.argv[1], src, count=1)
assert n == 1, 'initial_soc not found'
open(sys.argv[2], 'w').write(out)
PY
