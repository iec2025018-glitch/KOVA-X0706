# 33: MuJoCo env: start must sit 5 cm clear of the fall line (side seed 15)

| | |
|---|---|
| Component | `fastsim/mujoco/tasks_env.py`, `_start_ok()`; new class constant `START_FALL_MARGIN = 0.05` |
| When | 25 Dec 08:20–08:30, installed once the seed-777 eval that was using the file had finished |
| Backup | `masqiller_tests/results/tasks_env.py.pre_startmargin` |

## Symptom
Side seed 15 (patch 74, turned 90°, 31° under the wheels) "tipped" at 0.15 s with every controller, scripted included.
Found in the false-tip fix (change 22), left as an open residual.

## Root cause
During the 1 s braked settle the robot slides 0.65 m down the patch and ends at z = −0.454 m. The step() fall test
flags `z − max(ground, −0.3) < −0.15`, which is z < −0.45 m where the patch lies below −0.3 m. The start check
`_start_ok()` used the same −0.15 line, so a start 4 mm from "fallen" was accepted and then flagged one step later.
That counted as a controller failure but was really an env artefact.

## What was changed
`_start_ok()` now requires the settled start to be at least `START_FALL_MARGIN` (5 cm) above the fall line. A start
that fails it is treated like every other infeasible start: the env takes the next candidate patch (the same
deterministic `yos_alt` path that already handles starts that are already tipped).

## Why this way
- The fall test itself (inside step()) is unchanged, so real falls during an episode still count.
- The smallest change: one comparison in the start check. It does not touch the catch plane or `heights()`, so every
  other start and the synthetic tasks are bit-identical.
- 5 cm is about one wheel radius: a start closer to the fall line than that is not a fair start for any controller.

## Evidence
- `test_yos_spawn.py`: ALL PASS (10/10) with the fix. The test was run on a sibling copy linked to the same patch data,
  then on the live file after install.
- Seed 15 side, old vs new: old start z −0.454, tipped at 0.15 s; new: rotation 3 of patch 74 rejected, start z −0.346,
  no tip in 2 s.

## Side effects
- Starts within 5 cm of the fall line now take the next patch. That slightly changes which patches some slope or side
  episodes use, so Yosemite slope/side numbers from before 08:30 are not bit-comparable (expected shift: small, only
  near-fall starts).
- Not in the GPU env: it has no Yosemite patches.

## How to roll back
Copy `masqiller_tests/results/tasks_env.py.pre_startmargin` back, or set `START_FALL_MARGIN = 0.0`.
