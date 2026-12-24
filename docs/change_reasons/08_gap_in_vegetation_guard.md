# 08: Do not store a passage ("gap") seen in vegetation (gapveg guard)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_core.py`, `Policy.gap_memory()` |
| When | Installed 25 Dec 03:46:57, md5 `97d961a966fa`, tests "4 passed" (`risk_suite/runs/gapveg_install.txt`) |
| Status | **Live** |
| Backup | `~/swerve_metrics/masqiller_tests/results/reconfig_core.py.pre_gapveg` (staged copy kept as `results/reconfig_core.py.gapveg_staged`) |
| Test | `test_passage_exit.py::test_gap_in_vegetation_is_not_remembered` |

## Symptom
**Y2b_meadow_lean_v7z** (dry meadow, v7 vegetation + zbase, 03:16–03:33): leg 2 path_blocked at x 9.11 from t 155 s to
the end (164 s). Reasons gap_too_narrow|height_conflict|width_conflict, with gap/gap_memory on a meadow that has no
passage. Lift 65–69 mm plus step_too_high at the block; width narrowed (payload across 0.25).

## Root cause
(PROGRESS_LOG 03:36) The trigger was a path_clearance "obstacle" in grass behind the robot at x ~9.2, partly tied to
zbase (change 06). The gap memory from change 07 made it worse: in 1136 of 1142 meadow rows with a gap requirement,
vegetation was active, so tufts on either side were stored as passage walls on leg 1. On the reverse leg the memory then
forced a 236 mm target, width_conflict and gap_too_narrow.

## What was changed
Diff `.pre_gapveg` → live, +5/−1. In `gap_memory()`, `veg` is true if any requirement is `vegetation` or the state's
`veg.veg_h` is set. While `veg` is true, a `gap` requirement is **not recorded**. Spots already stored still apply.

## Why this way
- **A passage worth remembering has solid walls.** Grass "walls" are porous, and the robot can push through them.
  Remembering them only adds false constraints.
- **The narrowest possible change:** one condition at the recording step. Live gap requirements in vegetation still
  apply, so a real narrow passage between bushes is still narrowed for while it is seen. It just isn't remembered.
- **Alternative: decay stored gaps faster in vegetation.** This still stores false walls, and the decay time would be
  one more tuning parameter. *(Reasoning for this document.)*

## Evidence
- Unit test (4th in `test_passage_exit.py`): a gap seen with a vegetation requirement is not stored, and a solid passage
  still is. "4 passed" at install.
- **Y2b_meadow_lean_v7g** (gapveg + **zbase off** for this run only, T_SIM 320, 03:47–03:58): **FAIL**, leg 1 PASS,
  leg 2 to x 5.31. Leg-2 blocks: x 13.66 30.6 s (cleared), x 9.13 < 2 s (cleared; v7z never cleared there), x 6.42
  74.4 s (cleared), x 5.31 repeated to the end (gap_too_narrow, passage_cells 3).
  - **Caveat: two changes at once.** v7g changed both gapveg and zbase (off), so this run cannot separate them. The
    risk suite attributes the x 9.2 clearing to zbase, and notes "gap logic still firing in vegetation (passage_cells
    3)" at x 6.4 / 5.3. A live *gap* requirement in grass (not the memory) still blocks there. This guard does not
    cover that, and v8 (change 02) targets it.
- **No-vegetation regression:** R10 (03:36–03:46) finished **before** the install at 03:46:57, so no reconf
  regression ran with this exact code. In logic, the guard is inactive with 0 vegetation cells (reconf has none). The
  Yosemite RL baseline `rocks_base_final` (04:20, live stack) PASSED. A dedicated reconf run is not recorded.

## Side effects and risks
- A real narrow passage **between bushes** is not remembered, so the R6-type reverse-exit wedge (change 07) could come
  back in vegetated passages. Accepted for now: no such course exists in the tests or the demo.
- The meadow reverse leg still fails (x 5.31). This change is one step, not the fix.

## How to roll back
Copy `results/reconfig_core.py.pre_gapveg` back. No live change depends on it. The staged rocks-sigma change (17) was
made against the live file *with* this guard (`final_staged/reconfig_core.py.live_ref`), so that patch would need
re-basing.
