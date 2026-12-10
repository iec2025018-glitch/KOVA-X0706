#!/usr/bin/env python3
"""Full tier: the B5/D3 slip / stuck scenarios of ../slip/slip_test.py, run unchanged except for its domain assert
(domain 100 / partition regress_* instead of 87 / slip*) and its output folder (regress/slip_work), then scored by
../slip/analyze.py (replay of the recorded inputs through the current detector core + the live node output).
Run inside ../harness_yos.sh with LAUNCH_EXTRA as slip/harness.sh (odom_tf:=false drop_sensors:=d435i,lidar_l2) and
the 330 rpm motor model. Env: SLIP_SCENARIOS (comma list, default all), TAG."""
import json
import os
import sys
import time
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rlib import REGRESS, TESTS, emit, guard_env  # noqa: E402

guard_env()
WORK = os.path.join(REGRESS, 'slip_work')
SRC = os.path.join(TESTS, 'slip', 'slip_test.py')
OLD = "assert DOM == '87' and PART.startswith('slip'), (DOM, PART)"
src = open(SRC).read()
if OLD not in src:
    emit('slip.stage_error', 'slip_test.py domain assert changed; not run', SRC)
    sys.exit(0)
src = src.replace(OLD, "assert DOM == '100' and PART.startswith('regress'), (DOM, PART)")
mod = types.ModuleType('slip_test_regress')
mod.__file__ = os.path.join(WORK, 'slip_test.py')          # HERE = slip_work: logs/, data/, gt_logger.py shim
exec(compile(src, SRC, 'exec'), mod.__dict__)
tag = os.environ.get('TAG', 'regress')
_start = mod.start


def start_and_wait(cmd, name):
    """slip_test.start(), but the gt logger must be writing before the first scenario: in slip/data/v330 its first
    sample came at 30.9 s sim, so pit_drive_in had no ground truth and pit_wheel_in none before its drive start."""
    p = _start(cmd, name)
    if name == 'gt':
        out, end = cmd[-1], time.time() + 180
        while time.time() < end and not (os.path.exists(out) and os.path.getsize(out) > 0):
            time.sleep(0.5)
        print(f'gt logger writing after {180 - (end - time.time()):.0f} s wall', flush=True)
    return p


mod.start = start_and_wait
names = os.environ.get('SLIP_SCENARIOS', '') or ','.join(mod.SCEN)
t0 = time.time()
sys.argv = ['slip_test.py', names]
try:
    mod.main()
except SystemExit:
    pass
except Exception as e:  # noqa: BLE001
    emit('slip.stage_error', f'{type(e).__name__}: {e}', 'slip_test main raised')
emit('slip.wall_s', time.time() - t0, 'wall time of the scenarios (info)', 's', mode='info')
data = os.path.join(WORK, 'data', f'{tag}.jsonl')
sys.path.insert(0, os.path.join(TESTS, 'slip'))
import analyze  # noqa: E402
rows = analyze.load(data)
outs, _ = analyze.replay(rows, {})
for nm in [d['name'] for t, k, d, sc in rows if k == 'scenario']:
    r = analyze.scenario_metrics(nm, rows, outs)
    lv = analyze.scenario_metrics(nm, rows, outs, live=True)
    if r['expect'] == 'none':
        emit(f'slip.{nm}.false_alarms', r['false_alarms'], f"replay; live node {lv.get('false_alarms')}", tol=0)
    else:
        emit(f'slip.{nm}.detected', r.get('detect') is not None, f"expect {r['expect']}, first {r.get('first')}; live first {lv.get('first')}")
        emit(f'slip.{nm}.latency_s', r.get('latency'), f"gt_event {r.get('gt_event')} s; live latency {lv.get('latency')}", 's', tol=0.15)
os._exit(0)
