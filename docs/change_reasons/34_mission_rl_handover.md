# 34: mission_bt / rl_skill_runner: a new kerb after an RL success starts a fresh extraction (DRAFT, staged)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/mission_bt.py` (`Classify`, `Resume`, `stuck_check`, new `obstacle_progress` / `new_obstacle` / `obstacle_count` / `blocked_recover_check`, params); `masqiller_reconfig/scripts/rl_skill_runner.py` (`finish`); new test `masqiller_reconfig/test/test_mission_rl_handover.py` |
| When | 25 Dec. Staged only, NOT live: `masqiller_tests/results/fix6h/handover/` (`install.sh --check`, then `install.sh`) |
| Backup | written by install.sh: `results/fix6h/handover/mission_bt.py.pre_handover`, `rl_skill_runner.py.pre_handover` |
| Base md5 | mission_bt.py `b37def34…c19`, rl_skill_runner.py `92ddf761…42d` |

## Symptom
The Yosemite kerb section (kerbs of 40 / 60 / 80 mm in a row, `rlbridge/rl_yosemite_trial.sh … steps`): RL `steps_cross` crossed a kerb, and then the mission ended instead of attempting the next kerb.
- `runs/steps_cpufixtip_rec`: `rl_skill_ok … crossed the goal line (x 1.92 >= 1.90)` at t 30.5, `resume`, `path_blocked` (clear 0.008 m) at t 30.6, then `mission_failed: path_blocked` at t 50.7. There was no second extraction.
- `runs/steps_cpu_fix_rec`: RL started 3 times (2 ok, 1 fail). The third ended `bt_timeout`, reverse and push_pull were both `extract_blocked`, and the run ended `mission_failed: extraction_exhausted`.
- `runs/steps_cpu_fix_rec2`, `steps_cpu_final_rec2`: RL started 5 times (2 ok, 3 fail). The 3 fails were `bt_timeout` and then `no_runner_status` twice. Both runs ended `mission_failed: too_many_recoveries`.

## Root cause
1. **The RL runner crashes the first time a skill's result differs from the one before** (`rl_skill_runner.py:258`). The code was `(self.get_logger().info if state == 'succeeded' else self.get_logger().warning)(…)`. rclpy keys each logger context on the call site (function, file, line, bytecode offset). When one call site logs INFO and later WARN, rclpy raises `ValueError: Logger severity cannot be changed between calls.` `rlrunner.log` shows this traceback in steps_cpu_fix_rec, steps_cpu_fix_rec2, steps_cpu_final_rec2 and steps_gpu_fix_rec, all at `finish()`. Once the runner was dead, the next RL attempt received no `failed` status and waited `rl_max_s` (50 s, `bt_timeout`), and every later attempt failed after 3 s (`no_runner_status`). So after one success, every later RL attempt failed, and only the scripted extractions were left.
2. **A block after a success never started a recovery** (`mission_bt.py:669-671`, `BlockedStop` at `:510-524`). The policy flags the next kerb, right in front of the robot, as `path_blocked`. That is a terrain-gate branch under `navigate`, not a recovery trigger: `BlockedStop` waits `blocked_wait_s` (20 s) and then sets `failed='path_blocked'`. The BT has no idea of "obstacle", so a block right after a success is just another block, with no attempt.
3. **RL successes counted against one mission-wide budget** (`Classify` at `mission_bt.py:174` increments `recover_count` on every recovery; `Resume` at `:414` fails with `too_many_recoveries` when it is > `max_recoveries`, 4). The count is only reset by a new goal. Crossing kerbs 1 and 2 therefore used up the budget that kerb 3 needed.

## What was changed
- `rl_skill_runner.finish()`: two call sites, `self.get_logger().info(msg)` for succeeded and `self.get_logger().warning(msg)` otherwise. Nothing else changed.
- `mission_bt`, per-obstacle budget (all modes):
  - `Classify` calls `obstacle_count(bb)`. A recovery that starts at least `new_obstacle_m` (0.5 m) ahead of where the previous recovery began, measured along that recovery's travel direction, is on a **new obstacle**, but only if the previous recovery succeeded (`recover_ok`, set in `Resume`). On a new obstacle, `obstacle_n` restarts at 1, `obstacle_id` is incremented and a `new_obstacle` event is logged.
  - `max_recoveries` (4) is now per obstacle.
  - New `max_recoveries_total` (12) caps the whole mission (`mission_failed: too_many_recoveries_total`).
  - `new_obstacle_m: 0` restores the old single mission-wide count exactly.
- `mission_bt`, `rl_blocked_recover` (default true, read only when `rl_skills` is true):
  - In `stuck_check`, a `path_blocked` along the path becomes the recovery trigger `'path_blocked'` in two cases. The first is a new obstacle after a successful extraction. The second is a retry on an obstacle that such a block opened, while `obstacle_n < max_recoveries`.
  - In both cases the trigger also needs `recover_count < max_recoveries_total` and the goal not reached.
  - `Classify` maps that trigger with no stuck wheels to the class `blocked_front`, which runs RL `steps_cross` and then the scripted `reverse`.
  - Every other block goes to `BlockedStop` as before.
- New test file with 10 tests (below).

## Why this way
- It is the smallest change that gives "next kerb = fresh extraction". It reuses the existing recovery Sequence (Stop, Classify, RLSkill, scripted extractions, Resume) and the existing `blocked_front` class and its default `steps_cross` mapping. No tree nodes were added, so the tree with RL on or off is unchanged (`test_real_tree_off_identical_on_adds_four` still passes).
- "New obstacle" is measured as forward progress along the previous recovery's travel direction, not straight-line distance. A scripted reverse (about 0.3 m back) followed by the drive back to the same kerb therefore stays the same obstacle and keeps its count. An RL cross (1.9 m, with the kerbs 2.2 m apart) is a new one. The 0.5 m threshold sits well between those two cases.
- The path_blocked route is RL-only. Without `rl_skills` nothing can cross a block that the policy calls never-drivable (the scripted strategies only back out). `BlockedStop`'s rule ("no attempt, it would drive into it") is kept for every block that does not come right after a success.
- The runner fix keeps INFO for successes and WARN for failures in the log. A single `warning()` for both would also avoid the crash but would mislabel successes.

## Evidence
- Unit tests, run on an overlay (a copy of the live package with the staged files on top): the full `masqiller_reconfig/test` suite passes 60/60 (the 50 existing tests plus 10 new).
- New test `test_mission_rl_handover.py`, which replays the three-kerb course in a stub plant using the real subtree order and MissionBT's own methods:
  - Three kerbs, each followed by an RL success: triggers detector, path_blocked, path_blocked; classes stuck_corner, blocked_front, blocked_front; no mission_failed; the robot gets past the last kerb.
  - With `rl_blocked_recover:=false`: the bug comes back exactly (one rl_skill_ok, then mission_failed path_blocked 20 s later).
  - A block with no earlier success goes to BlockedStop.
  - A block on the same obstacle after a reverse is not treated as new.
  - The per-obstacle cap gives exactly `max_recoveries` attempts before BlockedStop.
  - The total cap works in both places it is checked: on the trigger and in Resume.
  - `new_obstacle_m: 0` reproduces the old count (5 kerbs give too_many_recoveries).
  - The runner's `finish()` logs succeeded, failed, succeeded, failed without raising. The old pattern raises (test power).
- Not run yet: no sim run. A Yosemite trial is needed to confirm the live behaviour.

## Side effects
- RL runs only: a block that the policy calls never-drivable, seen at least 0.5 m past a successful recovery, now makes RL `steps_cross` drive at it. In the sim that is the next kerb. On hardware it could be a person or a wall. `rl_skills` is opt-in and sim-only today. Before any hardware run with RL, set `rl_blocked_recover:=false` or add a height test, because the policy status does not publish the obstacle height.
- Failure reasons change for some RL runs. If the RL attempt and the scripted reverse both fail on such a block, the mission now ends `extraction_exhausted` straight away instead of `path_blocked` after 20 s.
- All modes: a mission whose earlier extraction succeeded and that then got stuck at least 0.5 m further on now gets a fresh per-obstacle count, capped by `max_recoveries_total: 12`. The scripted baselines (all stuck at the first kerb) and the rocks runs (0 extractions) are not affected.
- Possible later false trigger: when RL "succeeds" sideways (as in steps_cpu_fix_rec, axis_yaw -1.32 rad), the forward progress is small, so the next block counts as the same obstacle. This is conservative.

## How to roll back
`cp -p ~/swerve_metrics/masqiller_tests/results/fix6h/handover/mission_bt.py.pre_handover ~/ros2_ws/src/masqiller_reconfig/scripts/mission_bt.py`, the same for `rl_skill_runner.py.pre_handover`, then `rm ~/ros2_ws/src/masqiller_reconfig/test/test_mission_rl_handover.py`. The package uses a symlink install, so no build is needed. A parameter-only rollback of the BT part is `rl_blocked_recover: false` plus `new_obstacle_m: 0.0`.
