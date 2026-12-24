# 31 — RL skill runner: contract-v2 policies crashed at their first step

**Date:** 25 Dec 2026 04:31 · **Component:** `masqiller_reconfig/scripts/rl_skill_core.py` (`MTObsV2`) · **Status:** LIVE

## Symptom
First ever Yosemite RL trial with a learned policy in the loop (`rlbridge/runs/steps_gpubest_0420`, GPU best policy, kerb-steps section):
the RL skill was requested 6 times, 0 succeeded, 5 "failed", and the mission ended with `too_many_recoveries` at u 25.7 (the first 40 mm kerb) —
exactly where the scripted baseline also stopped. On its face that looked like "RL is no better than scripted".

## Root cause
`rlrunner.log` shows a Python traceback at the first control step:
`AttributeError: 'MTObsV2' object has no attribute 'action_split'` (rl_skill_runner.py line 321).
When the 160-dim observation contract (v2, "deployable-v1") was added, `MTObsV2` was derived from `LiteObs` instead of `MTObs`, so it never
got `action_split()` — the function that turns the 14 policy outputs into steer / wheel speed / lift / width commands. The runner process died, and
every later request failed with `no_runner_status`. **The policy never drove the robot.** The "fail" was a bridge bug, not a policy result.

## What was changed
One line in `MTObsV2`: `action_split = staticmethod(MTObs.action_split)` (+ a comment).
New regression test `masqiller_reconfig/test/test_rl_skill_core_v2.py` (2 tests).

## Why this way
- The policy file itself declares its action layout (`steer x pi/2, wheel x 10 rad/s, lift 0.04+0.04a, width 0.006+0.114a`), and both training
  envs use exactly that mapping (`fastsim/mujoco/tasks_env.py` lines 388-390, `fastsim/gpu_rl/gpu_env.py` lines 487-491). v1 already implements it,
  so reusing the v1 function guarantees identical scaling instead of a second copy that could drift.
- Alternative rejected: re-parenting `MTObsV2` onto `MTObs` — it would also inherit v1's 87-dim `obs_t` / `outcome` logic, a much larger behaviour change.
- Note: the CPU env drives ONE width (mean of the two outputs), the GPU env two; the driver passthrough receives both, as v1 always did. Unchanged here.

## Evidence
- Unit: `test_rl_skill_bt.py` + `test_rl_skill_core_v2.py` 9/9 pass; v1 and v2 splits identical on 20 random actions.
- Live: the 04:47+ Yosemite trials (rocks/steps, GPU and CPU policies) are the first valid RL-in-Yosemite results. Trials before 04:31 with a policy are INVALID as RL results (`steps_gpubest_0420`, `rocks_gpubest_0420`).

## Risks
None for the scripted path (BASELINE runs never load the runner). Only v2 RL skills change: from "always crash" to "run".

## Rollback
`cp masqiller_tests/results/rl_skill_core.py.pre_v2split ~/ros2_ws/src/masqiller_reconfig/scripts/rl_skill_core.py` (symlink install, no build).
