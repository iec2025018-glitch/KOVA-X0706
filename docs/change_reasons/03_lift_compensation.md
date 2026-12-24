# 03: Elevation map compensates for the body lift (lift_compensation)

| | |
|---|---|
| Component | `masqiller_navigation/scripts/elevation_mapper.py`: `__init__`, `on_cloud_js()`, new `lift_offset()`, the depth path and `on_cloud()` |
| When | Installed 25 Dec 02:01:22, together with change 04 (PROGRESS_LOG 02:04) |
| Status | **Live** |
| Backup | `~/swerve_metrics/masqiller_tests/results/elevation_mapper.py.pre_liftcomp` |

## Symptom
The robot stopped for good in front of, or on, the 90 mm granite rocks when it came back over them with the body raised.
- **e1_soak_live**: parked from t 148 s at x 8.27 (reverse-leg rocks), path_blocked for 299 s.
- **R4_live_base**: reverse leg of lap 2 path_blocked at x 9.16 (rocks), 19.3 s + 12.8 s (obstacle|rough|step_up).
- **g2_lowbatt12_live**: path_blocked on the side slope at x 13.45 from t 57 s to the end (183 s). It was first read
  as a battery or deadlock problem; L2 (below) showed it was this bug.
- The pre-fix runs show path_clearance ground_z of −0.12 to −0.14 (e1) on a deck at about −0.075.

## Root cause
The camera and the L2 lidar are mounted on the body. The four lead-screw lifts raise the body by 0–80 mm. In TF,
however, `base_footprint → base_link` is a **fixed 0.12 m**. So with the body raised 45–50 mm, every fresh frame put the
ground 45–50 mm too low. Cells under and beside the body (the self-filter zone) kept their older, pre-lift heights, so
the map had a false step between old and new cells. The 90 mm rock then stood 0.125 m above the fresh, too-low ground,
which is above `obstacle_stop_h` 0.11 → path_blocked. The read-only tap of e1 (PROGRESS_LOG 02:04) found this.

## What was changed
Diff `.pre_liftcomp` → `.pre_zanchor`, +22/−1:
- New params `lift_compensation` (default **True**) and `lift_joints` (the four `*_lift_joint` names).
- The mapper now subscribes to `/joint_states` when either the dynamic self-filter or lift compensation is on. It was
  already subscribed for the width joints.
- `lift_m` is the **mean** of the four lift joint positions, set only when all four are present, and published in
  `/elevation_map/stats` as `lift_m`.
- `lift_offset(t)` adds `[0, 0, lift_m]` to the sensor → base translation. It is used for the depth camera (`tbc`) and
  for every cloud (`ts`).

## Why this way
- **The mean lift as a height offset; tilt from the IMU.** Unequal lifts tilt the body, and that tilt is already in the
  IMU attitude the mapper uses (code comment). Adding the mean lift corrects the height of the body origin. The lever arm
  from the body centre to the sensor is rotated by the IMU attitude, so to first order the sensor height is right too.
- **Lag is small.** The lifts move at 0.012 m/s (demo settings, PROGRESS_LOG 19:45). Even 0.1 s of joint-state latency
  is about 1.2 mm of height error, far below the 0.11 m stop threshold and the 2 cm map noise.
- **Alternative: put the lift in TF.** Moving `base_link` with the lift joints through robot_state_publisher would be the
  model-correct fix. Every TF consumer (Nav2, EKF, controllers, the stability guard) would then change at once, in the
  middle of a test campaign. The mapper-local fix touches one consumer and can be switched off with one parameter.
  *(This reasoning was written for this document; the agents did not record an alternatives list.)*
- **Alternative: raise `obstacle_stop_h`.** Rejected. 0.11 m is belly 66 mm + H_MAX 80 mm − 35 mm clearance, the
  physical limit of what the belly clears at full lift (`final_staged/ROCKS_MARGIN_NOTE.md`). Raising it would make a
  real 0.12 m rock "drivable".

## Evidence
- **L1_liftcomp** (reconf, lean, 02:01–02:16): **PASS on the rocks**. Reverse legs over the rocks 24 rows, 0
  path_blocked. `lift_m` present in 25/25 stats samples (0–0.037 m). One residual 0.5 s path_blocked blip at x 3.11
  (forward leg 3, lift 62 mm, ground_z −0.116). It was later judged not to be under-correction or lag; the likely cause
  is a one-sided passage-wall tick (PROGRESS_LOG 02:30).
- **L2_liftcomp_g2** (low battery 12 % + side slope, 02:24–02:31): **ALL PASS**. Slope crossed both ways, reverse rocks
  0 path_blocked, no path_blocked at all, `lift_m` in 12/12 samples. g2 (same case, pre-fix) had blocked at x 13.45.
- Offline (grass agent, PROGRESS_LOG 02:06): ground under the robot −0.049 → ~0 m with lift comp on the v5 recording.
- Every later run has it: R8, R9, R10 (reverse rocks 0 path_blocked), Y5, Y6 (ALL PASS).

## Side effects and risks
- **If a lift joint is missing from `/joint_states`, `lift_m` silently stays at its last value** (0 at start). The
  stats field `lift_m` shows it; check it in any new launch configuration.
- **Real robot.** The correction is only as good as the lift position estimate (lead-screw encoder or step count). Lift
  backlash or a missed homing becomes a map height offset.
- The residual phantom steps at high lift (L1 x 3.11) are not caused by this change. They were traced to the cloud
  z-alignment (changes 05 and 06).

## How to roll back
- No file copy needed: set the parameter `lift_compensation: false` (in `sensors.yaml`, or with
  `MAPPER_PARAMS='{"lift_compensation": false}'` in the risk-suite harness, see change 10).
- File: `results/elevation_mapper.py.pre_liftcomp`. That backup also predates changes 05 (anchor) and 06 (zbase).
