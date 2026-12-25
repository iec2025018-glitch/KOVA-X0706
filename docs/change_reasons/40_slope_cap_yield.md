# 40: Side-slope lift cap yields to a nearby clearance lift (opt-in)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_core.py` (`Policy.requirements()` end, new DEFAULTS `slope_cap_yield_m`) |
| When | 25 Dec 2026 19:35 (sim owner, from the rear_rocks analysis by the freeze_grass helper) |
| Status | **Live, OFF by default** (`slope_cap_yield_m = 0.0` = old behaviour, byte-identical decisions). Switched on per run with `risk_suite/stack_yield.launch.py` + `RECONF_PARAMS='{"slope_cap_yield_m": 1.5}'` |
| md5 | v1 `9b6b0fd6` (19:35, applied inside `requirements()`), v2 `d77fd200` (19:40, `slope_yield()` applied after `remember()` in both passes of `decide()`). Backups `masqiller_tests/results/reconfig_core.py.pre_slopeyield` (mapfix base) and `.pre_slopeyield2` (v1) |
| Tests | new `masqiller_reconfig/test/test_slope_cap_yield.py` (ALL OK, incl. a memory-on case); reconfig pytest 81 passed + 1 xfail; test_reconfig_core ALL OK |
| Rollback | `cp masqiller_tests/results/reconfig_core.py.pre_slopeyield ~/ros2_ws/src/masqiller_reconfig/scripts/reconfig_core.py` (symlink install, no build) |

## Symptom
Y2b_meadow_v10 (grass out-and-back, changes 35/36/38 live): the return leg stopped at x 9.05 on the 90 mm granite rocks
(lane x 8.3–10) from t 146 s to the end of the run (t 320). The out-leg crossed the same rocks at lift 40–54 mm.

## Root cause (fix6h/rear_rocks analysis)
- On the return leg the policy sees a 3 deg side slope (x 11.2 → 9.4) between the robot and the rocks.
- The side-slope rule sets `h_max = H_MIN` ("lift to 0, leave the leveler all 80 mm to lean"). The lift plan applies
  requirements nearest first and defers a farther one that conflicts, so the nearer slope bins held the lift at 0
  (`height_conflict`), and the rocks' lift need waited.
- The slope flag dropped at x 9.34. The lift target then rose to 28–38 mm, but the rear edge was already over the rock band.
  Lift speed is 12 mm/s, so 60 mm takes about 5 s, which is 0.75 m at 0.15 m/s. Then `path_blocked` (clear 0.14 m), confirmed 3/3 by change 35, and 6 fail/retry
  cycles followed.
- The out-leg passed because the front camera put the rocks in the map 1 m ahead, nearer than the slope bins.
- `step_too_high` here = a step-layer jump > `step_climb_max` 0.04 m in a bin (wheel climb), not "beyond the lift".
- camera_rear only colours lidar hits; the return-leg heights come from the L2 lidar.

## Fix
The slope cap is a preference, not a safety limit (the live tip margin has its own `margin` requirement, which lowers
the lift when the margin is low). With `slope_cap_yield_m > 0`, a side-slope cap of `H_MIN` is raised to the largest
belly-clearance lift (`step_up/step_down/rough/ditch` h_min) needed within that distance. This only happens if the tip
model still finds a width for that slope at that lift (`width_for_side(phi, need, tip_reserve_deg)`), and never on a
`grip_limited` slope. Pass 2 of `decide()` then sizes the width for the higher lift as before.

## Evidence
- Unit test (scene: 3.5 deg slope bins u 0–0.4, 90 mm rock bins u 0.8–1.1):
  - off: lift 0 + height_conflict;
  - yield 1.5 m: lift 59 mm, no conflict;
  - yield 0.5 m: no yield;
  - grip-limited slope: no yield.
- Live v1, `risk_suite/runs/Y2b_meadow_v11_yield`: no effect. Same stop at x 9.0, target lift 0 under height_conflict.
  - v1 relaxed the slope cap in the raw per-tick list, before the requirement memory (`remember()`).
  - The memory keeps each side-slope cell as the median of its last sightings, so the older 'lift 0' sightings won.
  - v2 moves the yield after `remember()`, so it acts on the confirmed (and veg-damped) requirements the plan uses.
- Live v2 (`slope_cap_yield_m` 1.5), one row per run:

  | Run | Result |
  |---|---|
  | Grass Y2b_meadow_v12_yield2 | **ALL PASS**: lift 28–55 mm from x 10.85; first grass run with no false stop |
  | Grass Y2b_meadow_v12_rep2 | FAIL: return leg path_blocked at x 11.47 (tuft area) at lift 40–72 mm |
  | Grass Y2b_meadow_v12_rep3 | progress PASS (both legs), no_false_stop FAIL: pauses 11 s at x 13.6 and 23 s at x 5.4 |
  | Combined Yosemite Y11_yield | ALL PASS, min margin 29.7 deg (30.6 without) |
  | Reconf R_reconf_yield, _r2, _r3 | ALL PASS 3/3, min margin 25.8 deg (25.9 without) |

## Risk
Less lean room for the leveler on a side slope where rocks are near. The tip model and the live-margin requirement still
apply. Kept opt-in until it has run on the slope suites (side slope / bank) as well as the meadow.
