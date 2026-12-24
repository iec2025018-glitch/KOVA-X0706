# 04: path_clearance fits the ground on the travel side and adds a step-layer tolerance (rocks)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_core.py`: `DEFAULTS` and the path_clearance ground-plane / obstacle test |
| When | Installed 25 Dec 02:01:22 together with change 03 (PROGRESS_LOG 02:04: "elevation_mapper lift_compensation + path_clearance travel-side plane and step tolerance (backups .pre_liftcomp, .pre_rocks)") |
| Status | **Live** |
| Backup | `~/swerve_metrics/masqiller_tests/results/reconfig_core.py.pre_rocks` |

## Symptom
The same runs as change 03: **e1_soak_live** parked at x 8.27, **R4_live_base** path_blocked at x 9.16, both reversing
over the 90 mm rocks. Two separate weaknesses in the obstacle test showed up in the analysis (code comments in the diff):
1. The 1 m disc used to fit the local ground plane took in a map patch on the **far** side of the robot. That patch read
   5 cm lower, because map patches were fused at different base z or attitude. The plane settled between the two
   (−0.105 vs deck −0.075), and the 90 mm rock stood 0.125 m "above" it.
2. The step layer is the largest drop to 16 neighbours. On a deck with 1 cm noise, a 90 mm rock read 0.111 m, just over
   `obstacle_stop_h` 0.11: **27 of 40 noisy synthetic maps blocked**.
3. The disc also took in the floor **beside** a raised course (reconf slope entry x 12.5: ground 0.25 m below the boards
   at |y| > 0.7 m → plane −0.25, clearance 0 in the synthetic map).

## Root cause
The ground-plane fit was not restricted to the ground the robot is about to drive on. The step-layer test had no noise
margin, while the stop threshold equals the physical clearance (see change 03).

## What was changed
Diff `.pre_rocks` → `.pre_passage`, +20/−3:
- New defaults: `ground_back_m` 0.2 (fit only cells with u > −0.2 m in the travel direction; < 0 = old behaviour, the
  whole disc), `ground_side_m` 0.15 (and within 0.15 m beside the swept corridor), `obstacle_step_tol` 0.02 m.
- The plane uses `near = (d2 < 1) & smooth & fwd`. Fallbacks: the same within 2 m (3D lidar only), then the old 2 m
  disc without the travel-side restriction.
- Obstacle cells: `step ≥ stop_h + tol`, **or** `step ≥ stop_h` and also `stop_h` above the plane (`hi & (steep | stp)`).

## Why this way
- **Physical rule: an obstacle stands on the ground you drive on.** Restricting the plane to the travel side and the
  corridor margin removes the far-side and off-course floor that has nothing to do with the next 1 m of travel. The
  travel direction already flips with reversing (u is along travel), so the rule also holds on reverse legs.
- **A 2 cm tolerance only for step-layer-only evidence.** A real obstacle of 0.11–0.13 m is still caught by the second
  branch, because it is also ≥ 0.11 above the travel-side plane. Only the case "step layer says 0.111 but the cell is
  not above the plane" is no longer lethal. That is the noise case.
- **Not raising `obstacle_stop_h`:** it is the clearance limit at full lift (change 03).
- **Not chosen tonight: a sigma-discounted stop test.** It is staged separately as change 17, not installed, because it
  changes the stop rule more broadly.

## Evidence
- **L1_liftcomp** (with change 03): reverse rocks 24 rows, 0 path_blocked. rs_analyze ALL PASS, 4 legs.
- **L2_liftcomp_g2**: ALL PASS, no path_blocked at all.
- Later runs R8/R10/Y6: reverse rocks 0 path_blocked.
- Offline, after the fix (`final_staged/ROCKS_MARGIN_NOTE.md`, live path_clearance, 60 noisy maps per cell): a 90 mm
  rock blocks 0/60 at σ 0 and 5 mm, 4/60 at 10 mm, 33/60 at 15 mm. A 110 mm rock blocks 60/60 at every σ.
- This change and change 03 were installed together, so their separate effects in live runs were not measured.
  Not recorded.

## Side effects and risks
- **Margin is still thin:** 90 mm rocks vs `obstacle_stop_h` 0.11 = 20 mm (risk suite open item). At 10–15 mm map
  noise, which is plausible on a real D435i, the course rocks block intermittently (4/60 and 33/60 above). The failure
  mode is "stops 0.2 m before the rock", never "drives into it" (ROCKS_MARGIN_NOTE). Exhibition guidance from that
  note: keep belly rocks ≤ 90–95 mm.
- A real obstacle that is a pure step and does not stand above the travel-side plane now needs 0.13 m in the step
  layer. Ditch edges and down-steps are handled by the separate ditch logic, not by this test.

## How to roll back
- Parameters: `ground_back_m: -1` restores the whole-disc plane; `obstacle_step_tol: 0.0` removes the tolerance.
- File: `results/reconfig_core.py.pre_rocks`. It also predates changes 07 (passage) and 08 (gap guard), so copying it
  removes those too.
