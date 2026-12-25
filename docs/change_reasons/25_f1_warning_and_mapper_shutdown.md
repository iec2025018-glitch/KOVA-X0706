# 25 — Missing depth camera warning (F1) + elevation_mapper shutdown traceback

**When:** 25 Dec 2026, staged 06:55. **Status:** INSTALLED 07:24:28 with 23 (same file, same `install.sh`).
**File:** `masqiller_navigation/scripts/elevation_mapper.py` (on grassfix v9). **Backup:** `results/elevation_mapper.py.pre_stalecut`.

## Symptom
- F1 (`runs/F1_cam_absent`): without the D435i the mapper logged only `depth /camera/depth/image_raw` at start and then
  stayed silent. Nobody could tell the main sensor was missing. The robot stopped safely before passage 1, with the
  map built from the L2 lidar only.
- F5 (`runs/F5_cmd_delay`): at the SIGINT stop the mapper exited with code 1 and the traceback `RCLError: publisher's
  context is invalid` from its publish timer.

## Root cause
- The mapper had no per-input liveness check.
- `main()` caught only `KeyboardInterrupt`. The shutdown race raises `RCLError` or `ExternalShutdownException`. Fix 09
  covered reconfig_policy / stability_guard / imu_cov_fill, not the mapper.

## Change
- New 1 Hz `check_inputs()`. It shows every input (depth topic + each `cloud_topics` entry): it warns, throttled to
  every 10 s, if an input has not arrived `input_warn_s` (2 s) after start: "depth camera missing? the map comes from
  the other inputs only". It warns every 5 s if an input goes silent: "silent for X s (frozen or dropped sensor)".
  Ages go into `/elevation_map/stats` (`input_age_s`, `map_age_s`). The logic is the pure `silent_inputs()`.
- `main()` uses the fix-09 pattern: catch `KeyboardInterrupt` / `ExternalShutdownException`; re-raise any other
  exception only while `rclpy.ok()`; guarded `destroy_node`; `rclpy.try_shutdown()`.

## Why this way
A warning in the mapper sits next to the data it is about. It needs no new node, and the same timer feeds the
staleness stats of change 23. The shutdown pattern is the one already reviewed in 09.

## Evidence
`test_map_freshness.py::test_silent_and_missing_inputs_are_reported` (never-arrived after the grace period, silent
input with its age, no false report). Sim: F2b logged "silent for" 8 times during the freeze. F2b and G3b had 0 tracebacks and 0 "process has died" at
the stop (F5 before: 1).

## Risks
Log volume: at most 1 line every 5–10 s, and only when an input is missing.

## Rollback
`./install.sh --rollback` (restores the v9 mapper).
