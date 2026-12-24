# 06: Accepted z-align offsets also correct the base z (`cloud_zalign_base_gain` 1.0, "zbase")

| | |
|---|---|
| Component | `masqiller_navigation/scripts/elevation_mapper.py`: new `apply_zalign()`, param `cloud_zalign_base_gain` |
| When | Installed 25 Dec 03:10:28, md5 `3196c40b903e` (`risk_suite/runs/zbase_install.txt`) |
| Status | **Live**, kept after R10. A deadband follow-up (`cloud_zalign_base_db` 0.01) is **staged** in grass v8, not installed. |
| Backup | `~/swerve_metrics/masqiller_tests/results/elevation_mapper.py.pre_zbase` |
| Test | `masqiller_navigation/test/test_cloud_zalign.py` tests 3–4 |

## Symptom
After change 05 (R8_zanchor_lean), the lap-2 start still showed step_up in 10 rows at x < 2 m (step_too_high 9, lift
rising to 59 mm). In the same run the mapper's base z wandered from +0.007 to −0.508 m over a lap (PROGRESS_LOG 03:00).

## Root cause
The offset z-align measures is a **base-z error, not an L2 error**. In the R7 tap the raw L2 ground matched the base z
to 2 mm. In R8 the base z walked −0.08 … −0.50 (IMU fallback / map-grade integration), and the L2 offset sat at the
±0.04 cap. So the camera (which follows the base z and is never aligned) and the L2 (which follows the map) wrote up to
4 cm apart. That is exactly `step_climb_max`, giving step_up / step_too_high (code comment in the diff).

## What was changed
Diff `.pre_zbase` → live, +16/−4:
- New param `cloud_zalign_base_gain` (default **1.0**).
- The new `apply_zalign(pw)` shifts the cloud by the accepted `dz` (as before) **and** adds `gain × dz` to the mapper's
  base z (`self.z`), so the camera frames that follow land on the map level too.
- `on_cloud()` now calls `apply_zalign()`.

## Why this way
- **Correct the source, not the symptom.** Changes 05 and 06 together turn the L2 into a height reference for the base
  z. The L2 sees the ground all around the robot, while the base-z integrator only sees IMU/odometry. One drifting
  quantity (base z) is corrected instead of two layers being patched against each other.
- **Gain 1.0** applies the whole accepted offset in one step (deadbeat). It is bounded by the 4 cm anchor (change 05)
  and the 30-cell minimum, so one cloud can move the base z by at most 4 cm.
- **Alternatives** *(reasoning for this document)*:
  - Align the camera too. That would give two aligned layers and still no fixed reference, so the whole map could walk.
  - Low gain (< 1). Slower, and it leaves a standing camera/L2 offset while driving. Not tested.
  - A deadband. This came later, as the staged v8 `cloud_zalign_base_db` 0.01 (see "Risks").

## Evidence
- `test_cloud_zalign.py` 4/4 with ROS sourced (`zbase_install.txt`: one collection error first, then "4 passed").
  `test_camera_and_lidar_stay_level_while_the_base_z_drifts`: camera − L2 level difference ≥ 0.035 m at gain 0, < 0.012 m
  at gain 1, under a 6 mm/frame synthetic drift.
- **Y6_zbase_lean** (yosemite_reconf out-and-back, src 477232520674, 03:10–03:16): **ALL PASS, = Y4**. Legs 70 s / 92 s
  (Y4 73 / 92). Reverse rocks: recovery 0, failed 0, blind 0. base_z −0.076 … +0.039 m over the run (R8: down to
  −0.508). |cloud_dz_raw| ≤ 0.002 (R8 up to 0.044). RTF 0.53.
- **R9_zbase_lean** (reconf, beside v7z at RTF 0.345): lap-2 start < 2 m **0 step_up / 0 step_too_high** (R8: 10 rows).
  New: a ~15 s width hold at the passage-1 entry with a 3.6 s path_blocked, so no_false_stop FAIL.
- **R10_zbase_rep** (alone, RTF 0.60, 03:36–03:46): **ALL PASS**. Passage 1 0 path_blocked and no pause, so R9's pause
  was attributed to load. Lap-2 start 0 step_up. **zbase KEPT.**
- **Counter-evidence in grass:** **Y2b_meadow_lean_v7z** (v7 + zbase) blocked at x 9.11 on leg 2, worse than v7 without
  zbase (x 5.36). **Y2b_meadow_lean_v7g** with zbase **off** (harness param, change 10) cleared x 9.13 in < 2 s. The risk
  suite reads this as "x 9.2 block = zbase-related".

## Side effects and risks
- **It is an integrator of every accepted offset.** In grass, the L2-vs-map bias (~1 mm per cloud on the v7z reverse
  leg) integrates: the base z walked −0.07 m in 40 s, and camera cells then landed 4–7 cm below the L2 / older cells
  (staged v8 comment). This is why v8 stages a 1 cm deadband: only |dz| beyond 0.01 moves the base z. A real tens-of-cm
  drift (R8) is still corrected to within the deadband. **v8 is not installed and has no recorded live evidence yet.**
- **Load sensitivity remains** (R9 at RTF 0.345). The risk suite lists wall-time gates as the suspected reason; that is
  not this change.
- **A feedback loop** now exists: base z → camera writes → map → z-align → base z. The anchor (≤ 4 cm per cloud) and the
  30-cell minimum bound it. Stability was shown only on the courses above.

## How to roll back
- Parameter, no file change: `cloud_zalign_base_gain: 0.0`. This is how v7g ran (risk-suite harness
  `MAPPER_PARAMS='{"cloud_zalign_base_gain": 0.0}'`, confirmed "Double value is: 0.0" in `runs/v7g_param_check.txt`).
- File: `results/elevation_mapper.py.pre_zbase`.
