# 36: Camera-blind speed cap: the speed logic learns that the depth camera is silent

| | |
|---|---|
| Component | `masqiller_navigation/scripts/elevation_mapper.py` (new `/elevation_map/input_status`, `input_status_msg()`), `masqiller_reconfig/scripts/reconfig_policy.py` (new `blind_cam()`, cap in `tick()`) |
| When | Staged 25 Dec 2026, 14:38–18:30 (mapfix helper), together with 35 |
| Status | **Staged, not live.** `~/swerve_metrics/masqiller_tests/results/fix6h/mapfix/` (`install.sh`, md5-guarded) |
| Base md5 | elevation_mapper `981a0491` (the live copy with 23 + 25), reconfig_policy `d23f6f72` |
| Tests | new `masqiller_navigation/test/test_input_status.py` (4); `masqiller_reconfig/test/test_mapfix.py` (3: rule + 2 node-level tests) |
| Backups (install.sh) | `fix6h/mapfix/elevation_mapper.py.pre_mapfix`, `reconfig_policy.py.pre_mapfix` |

## Symptom
F2b (`risk_suite/runs/F2b_cam_freeze_fix`): the depth camera froze for 30 s. The mapper logged "input
/camera/depth/image_raw: silent for X s" 8 times (change 25), but the robot drove on at full speed. The map stayed
fresh from the L2 lidar alone, so change 23 correctly did not stop it, and nothing slowed it down. This was the open
follow-up in 23 ("degraded-mode speed cap").

## Root cause
`silent_inputs()` fed only the log. No topic carried the silent-input state, so reconfig_policy could not tell a
camera-plus-lidar map from a lidar-only one.

## What was changed
1. **Mapper.** Every 1 Hz `check_inputs()` tick, it publishes `/elevation_map/input_status` (std_msgs/String JSON):
   `{t, warn_s, primary (= depth_topic), primary_silent, silent: [{name, age_s (null = never arrived)}], input_age_s}`.
   - The list comes from the same `silent_inputs()` as the warnings: silent longer than `input_warn_s` (2 s), or never
     arrived after that start-up grace.
   - The publish is guarded, so a failure logs one warning every 30 s and never kills the timer.
2. **Policy.** It subscribes to the topic. `blind_cam(status, now, recv, input_status_timeout_s)` says blind when the
   status names the primary among the silent inputs. When blind, and `blind_cam_speed > 0` and mode ≠ fixed:
   - speed limit = min(limit, `blind_cam_speed`);
   - flag `camera_blind`, reason `camera_blind`;
   - throttled warning (every 5 s): `camera_silent (... silent 3.4 s > 2.0 s)` or `camera_missing (...)`;
   - `status.inputs = {blind, why, silent}`.
   - No status, or a status older than `input_status_timeout_s`, means no cap. That covers an older mapper without the
     topic; a dead mapper is caught by 23's stale-map stop.

| parameter | node | default | meaning |
|---|---|---|---|
| `blind_cam_speed` | reconfig_policy | 0.08 m/s | cap while the primary depth camera is silent or missing (0 = off) |
| `input_status_timeout_s` | reconfig_policy | 3.0 s | an input_status older than this is ignored |
| `input_warn_s` | elevation_mapper | 2.0 s (unchanged) | silent threshold, shared by the log and the cap |

## Why this way
- **The mapper decides "silent".** It already owns the per-input clocks and `input_warn_s`, so the log and the cap
  can never disagree. The policy only reads the verdict.
- **0.08 m/s = `v_blind`,** the existing creep speed for unmapped ground. On a lidar-only map (no near ring, sparse)
  0.08 m/s × the ~1.3 s map-stale detection of 23 ≈ 0.1 m, well inside the 0.20 m obstacle stop margin.
- **A cap, not a stop:** the lidar map is fresh and valid (F2b, change 23). A stop would strand the robot for any
  camera dropout.
- **A missing camera counts too** (F1: no D435i at all). It is the same degraded map, so it gets the same cap.

## Evidence
- `test_input_status.py`: camera frozen → reported and capped; lidar frozen with the camera live → no cap; camera
  missing → reported only after the 2 s grace; a 1.5 s hiccup → no cap.
- `test_mapfix.py`:
  - the rule (stale status and no status → no cap);
  - node-level `ReconfigPolicy.tick()` on a flat fresh map: limit (> 0.08, the normal flat-map value) → 0.08 with `camera_blind` in flags and
    reasons, and back to the normal value with a lidar-only silence or no status;
  - `blind_cam_speed 0` = off, and a cap above the policy limit never raises it.
- Suites on a staged overlay: navigation 16/16, reconfig 71 passed + 1 xfailed (35's open item),
  `test_reconfig_core.py` ALL OK.
- Not yet run in sim.

## Side effects and risks
- **Onset delay:** `input_warn_s` 2 s plus up to 1 s for the 1 Hz status, so about 3 s, or about 1 m at 0.35 m/s,
  still at full speed. **Release:** up to 1 s after the camera returns. Lowering `input_warn_s` also changes the log.
- Runs without a depth camera (F1, any lidar-only rig with the default `depth_topic`) now drive at 0.08 m/s for the
  whole run. Set `blind_cam_speed: 0` for such rigs on purpose.
- mission_bt `no_progress` (0.04 m in 4 s) is not triggered at 0.08 m/s (0.32 m in 4 s).
- Log volume: at most 1 line every 5 s, and only while blind.

## Sim check to run after install
**F2b camera freeze (t 50–80 s):**
- `camera_blind` in the status from about t 52–53 s to about t 81 s, and the speed limit ≤ 0.08 m/s over that span;
- 0 `map_stale` / `no_map` rows (unchanged from F2b);
- no `path_blocked` beyond F2b's own;
- the lap still completes. Travel during the freeze ≤ about 2.5 m (F2: 5.5 m at 0.35 m/s).

## How to roll back
`fix6h/mapfix/install.sh --rollback`, or `blind_cam_speed: 0.0` in the reconfig_policy parameters and a restart (no
parameter callback). The mapper topic on its own is harmless.
