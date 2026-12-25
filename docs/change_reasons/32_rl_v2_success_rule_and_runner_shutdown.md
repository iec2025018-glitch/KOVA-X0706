# 32 — RL skill v2: success rule did not match training; runner shutdown traceback

**Date:** 25 Dec 2026 05:45 · **Component:** `masqiller_reconfig/scripts/rl_skill_core.py` (`MTObsV2.outcome`), `rl_skill_runner.py` (`main`) · **Status:** LIVE

## Symptom
After fix 31 the learned policies really drove the robot in Yosemite (driver log: "module passthrough: driving the modules directly").
Kerb section, CPU policy (`rlbridge/runs/steps_cpu_final_rec`): the robot reached lane u 31.25 (scripted baseline: u 25.7, stuck at the first
40 mm kerb, 3 runs) — i.e. it crossed the 40 and 60 mm kerbs — yet every one of the 5 RL attempts ended `timeout 30 s`, never `succeeded`.
Progress at the first timeout: x 4.22 m, y -1.25 m, **yaw_rel -6.37 rad (a full turn)**; later attempts ended facing backwards (yaw ≈ ±π).
GPU policy (`steps_gpu_final_rec`): u 27.7, also 5 × timeout. Also 1 traceback at shutdown in `rlrunner.log` (RCLError "publisher's context is invalid").

## Root cause
1. `MTObsV2` re-used the v1 success test (`outcome = MTObs.outcome`): goal tasks succeed only **within 0.10 m of the goal POINT**.
   Training does something different. `fastsim/mujoco/tasks_env.py` line 443 and `fastsim/gpu_rl/gpu_env.py` line 312: slope / side / steps / narrow / ditch
   succeed when the robot **crosses the goal LINE** (`x >= goal_x - 0.1`); other tasks use 0.2 m (omni 0.12 m + heading + speed, slip 0.25 m + heading).
   A policy trained to drive over a line does not stop on a point: it drove past it, the goal vector in its observation then pointed backwards,
   so it turned round to go back (the full turn / ±π headings), and the 30 s skill timer expired. The skill was judged by a different exam than the one it was trained for.
2. The runner's `main()` had no handler for the RCLError rclpy raises when SIGINT arrives mid-publish — the same shutdown race fixed in 09 for reconfig_policy et al.

## What was changed
- `MTObsV2.outcome()`: its own method mirroring the training success rule exactly (line tasks, omni, slip, default 0.2 m); `stuck` keeps the v1 corner-on-plane test.
- `rl_skill_runner.main()`: catch the shutdown-time exception only when the context is already shut down (`if rclpy.ok(): raise` keeps real errors), guarded destroy, `rclpy.try_shutdown()`.
- Tests: `test/test_rl_skill_core_v2.py` +2 (line tasks succeed past the point incl. the logged 4.22 m / -6.37 rad case; short of the line does not; slip tolerances).

## Why this way
- The deploy-side test must be the training-side test, or sim-to-sim comparisons measure the bridge, not the policy. Copying the rule from both training envs
  (they agree for the line tasks) was chosen over inventing a "reasonable" new rule.
- Alternative rejected: longer skill timeout — it would hide the mismatch and let the policy wander back and forth.
- Alternative rejected: re-parenting MTObsV2 on MTObs (see 31).
- Stuck untouched: the GPU env's stuck success also requires holding the escape for `hold_steps`; that difference is noted, not changed tonight (no evidence it fails in Gazebo yet).

## Evidence
- Unit: `test_rl_skill_bt.py` + `test_rl_skill_core_v2.py` 11/11 pass.
- Live: recorded re-runs `steps_cpu_fix_rec`, `steps_gpu_fix_rec`, `steps_cpu_fix_rec2`, `steps_base_rec3` (queued 05:46) — results go in the final report and recordings/yosemite_rl.

## Risks
Line tasks now report success earlier (on crossing); the BT then resumes normal driving from there — this is the behaviour the skill was designed for.
Off-axis success (|y| large) counts, as in training; the BT's own lane keeping takes over afterwards.

## Rollback
`masqiller_tests/results/rl_skill_core.py.pre_v2outcome`, `masqiller_tests/results/rl_skill_runner.py.pre_shutdowntb` (symlink install, no build).
