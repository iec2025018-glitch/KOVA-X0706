# 10: Risk-suite harness: per-run mapper parameters without editing live code (STACK_LAUNCH / MAPPER_PARAMS)

| | |
|---|---|
| Component | `~/swerve_metrics/masqiller_tests/risk_suite/stack_mapperparam.launch.py` (new) and `risk_suite/rs_run.sh` |
| When | 25 Dec 03:40 (file docstring) |
| Status | **Live (test harness only)**. The demo and the package code are unchanged. |
| Backup | none needed: the launch file is new, and `rs_run.sh` falls back to the old launch when `STACK_LAUNCH` is unset |

## Symptom
After Y2b_meadow_lean_v7z blocked at x 9.11, two suspects were live at once: the new gap-in-vegetation guard (change 08)
and zbase (change 06). To separate them, the next run needed zbase **off**, but the RL trial and the other runs were
using the live source tree. Editing live code for one run would have changed what every other running stack loaded
(see README, "never edit live code during a trial").

## Root cause
The harness could only launch `planning/demo/reconf_demo.launch.py`, which has no way to override elevation_mapper
parameters per run.

## What was changed
- `stack_mapperparam.launch.py`: a **copy** of `reconf_demo.launch.py`. Diffing the two gives exactly three
  differences: the docstring, a fixed demo-dir path, and `json.loads(os.environ.get('MAPPER_PARAMS', '{}'))` appended
  to the elevation_mapper parameter list.
- `rs_run.sh`: `ros2 launch ${STACK_LAUNCH:-$D/reconf_demo.launch.py}` (line 86). The provenance header records
  `stack_launch … mapper_params …` when it is used (line 66).

## Why this way
- **The parameter override is per process.** Only the run that sets `STACK_LAUNCH` gets the changed parameter, and the
  live files stay byte-identical. That keeps the src sha of every concurrent run meaningful.
- **Recorded in provenance.** Each run's header says which launch and which params it used, so a reviewer can see that
  v7g was not the live configuration.
- **Risk of drift:** a copy can fall behind the original. Right now it differs only in the three lines above. Re-diff it
  before reuse.

## Evidence
- **Y2b_meadow_lean_v7g**: the provenance line reads `stack_launch …/stack_mapperparam.launch.py mapper_params
  {"cloud_zalign_base_gain": 0.0}`. `runs/v7g_param_check.txt` shows the running node reported "Double value is: 0.0".

## Side effects and risks
None for the robot code. For analysis: any run made with `STACK_LAUNCH` set is not the live configuration, and its
summary must not be counted as live-stack evidence.

## How to roll back
Unset `STACK_LAUNCH` (the default). Delete `stack_mapperparam.launch.py` if it is no longer wanted.
