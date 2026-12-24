# 05: L2 cloud z-alignment (v3) and its anchor `cloud_zalign_max` 0.04 m (zanchor)

| | |
|---|---|
| Component | `masqiller_navigation/scripts/elevation_mapper.py`: `on_cloud()`, `zalign()`, params `cloud_zalign*` |
| When | z-align: about 00:24–00:37, 25 Dec, part of grass fix v3 (PROGRESS_LOG 00:37). Anchor: installed after R7 (R7 ran 02:36–02:47; R8 started 02:47 with it). Exact install time not recorded. |
| Status | **Live** (z-align on, `cloud_zalign_max` 0.04) |
| Backups | `results/elevation_mapper.py.pre_zalign` (before z-align), `results/elevation_mapper.py.pre_zanchor` (before the anchor) |
| Test | `masqiller_navigation/test/test_cloud_zalign.py` (tests 1–2 belong to this change; 3–4 to change 06) |

## Symptom
**A. Why z-align was added (Y2b_v2, 00:03–00:11).** The base z (integrate_z / IMU fallback, lift moves) drifts a few cm
between frames. The camera refreshes the map ahead, but the 360° L2 also writes behind and beside the robot from older
z, so cells fused at different times disagree. The result is false steps, roughness and side slope behind the robot:
on open ground the rear map had 18.5 % lethal cells vs 6.7 % ahead (code comment in the diff).

**B. Why the anchor was added (R7_passage_lean, 02:36–02:47).** Lap 2 stuck at its start, x 0.20, from t 211 s to the
end (149 s), path_blocked|step_too_high, lift 80 mm. The same lap-start phantom also appears in L1, L2 and R4–R7
(PROGRESS_LOG 02:45).

## Root cause
- A: no common height reference between frames fused at different times.
- B: z-align aligned each L2 cloud to the map it overlapped, which was mostly the L2's **own earlier writes**. Its level
  therefore walked away from the base z: `cloud_dz` −0.085 … −0.12 for the whole reverse leg. The camera is never
  aligned and kept writing at the base z, so a 0.115 m step formed where camera cells meet L2 cells. That step read as
  step_up 0.12, rough, a "gap" at the edge and an obstacle, which led to lift 80 mm and path_blocked.

## What was changed
- **z-align** (`.pre_zalign` → `.pre_v5`, +36 lines). For each cloud, take the cells that are locally flat in this frame
  (≥ 2 points, z spread < `cloud_zalign_flat` 0.02 m) and already known in the map. `dz` is the median of map − frame
  over those cells, using only offsets below `cloud_zalign_gate` 0.15 m and at least `cloud_zalign_min` 30 cells. The
  cloud is shifted by `dz` before fusing; otherwise it is fused unchanged. `cloud_dz` is published in stats.
- **Anchor** (`.pre_zanchor` → `.pre_zbase`, +13/−1). A new param `cloud_zalign_max` 0.04 m: if |dz| > 0.04 the cloud
  is fused **unshifted**. The Kalman gate then resets the walked cells to the base-z level. `cloud_dz_raw` (before the
  cap) is published.

## Why this way
- **Median over flat cells:** robust to grass, edges and moving parts. Only surfaces that are flat within 2 cm in this
  frame vote, and the median ignores a minority of bad cells.
- **Why 0.04 m.** Real frame-to-frame drift is a few cm (code comment), so an offset well beyond that means the
  reference (the map) is wrong, not the frame. 0.04 m equals the policy's `step_climb_max` (R8 notes), the level at
  which a height difference starts to count as a step. A cap there keeps the false step the alignment itself can create
  at or below that level. R8 confirmed the cap holds: |cloud_dz| ≤ 0.0392 in 20/20 samples. The exact choice of
  0.04 m vs another value was not otherwise recorded.
- **Alternatives** *(reasoning for this document)*:
  - Align only to camera-written cells. This needs a per-cell source tag (memory and CPU in Python) and the camera
    sees only ahead, so it does not work while reversing.
  - Drop z-align entirely. That brings back A (rear map 18.5 % lethal on open ground), which breaks the reverse legs
    the rear lidar was added for.
  - Fix the base z itself. That was done next, as change 06.

## Evidence
- A: **Y2b_meadow_lean_v3** (z-align + other v3 parts) is mixed, as in change 02. Offline lane lethal cells 172 → 24
  for v3 as a whole. z-align was not isolated. Not recorded.
- B (anchor):
  - **R8_zanchor_lean** (src dc22839b3fcc, 02:47–02:57): **rs_analyze ALL PASS**, 4 legs, no stall.
    |cloud_dz| ≤ 0.0392 in 20/20 samples (raw −0.041…+0.044). Lap-2 start x 0.2–3.3: **0 path_blocked** (R7: stuck
    149 s).
  - Residual: step_up still in 10 rows at x < 2 m on lap 2 (step_too_high 9, lift to 59 mm), vs 0 on lap 1 (R5 same
    window: 20 rows, lift 80 mm). The phantom was halved, not gone, and change 06 addressed it.
- Unit test `test_cloud_zalign.py`: `test_small_drift_is_still_corrected` (−0.02 m offset is applied) and
  `test_walked_map_is_not_followed` (−0.12 m raw → not applied). "test_cloud_zalign 3 PASS" at staging (PROGRESS_LOG
  02:45), 4/4 after change 06.

## Side effects and risks
- When the map is genuinely off by > 4 cm (a large base-z jump), alignment is refused and the step at the boundary
  persists until the Kalman gate resets the cells. That is the R8 residual, and the reason for change 06.
- The demo stack feeds the mapper **ground-truth odometry** (`odom_topic: /odom_gt` in `reconf_demo.launch.py`), a
  sim-only shortcut. On the real robot the x/y and z odometry will be noisier, so z-align will do more work. The
  4 cm cap may then refuse more often. Untested.
- The new tests are **not wired into `colcon test`**: `masqiller_navigation/CMakeLists.txt` has no test entries. Run
  them by hand with ROS sourced (`zbase_install.txt` shows one collection error before ROS was sourced, then 4 passed).

## How to roll back
- Parameters: `cloud_zalign_max: 0.0` disables the anchor; `cloud_zalign: false` disables z-align.
- Files: `results/elevation_mapper.py.pre_zanchor` (also undoes change 06), `results/elevation_mapper.py.pre_zalign`
  (also undoes changes 03 and 06 and grass v5's cloud flag).
