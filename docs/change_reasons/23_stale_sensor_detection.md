# 23 — Stale sensors: a frozen camera / lidar / IMU must not look like a fresh map

**When:** 25 Dec 2026, staged 06:55 (test lead). **Status:** INSTALLED by main 25 Dec 07:24:28 (staged in
`~/swerve_metrics/masqiller_tests/results/final_staged/fixes/` (`install.sh`, md5-guarded, on grassfix v9).
**Files:** `masqiller_navigation/scripts/elevation_mapper.py` (built on grassfix/staged_v9, base md5 49114cf4),
`masqiller_reconfig/scripts/reconfig_policy.py` (base d13419fa). **Test:** new `masqiller_navigation/test/test_map_freshness.py`.
**Backups (made by install.sh):** `results/elevation_mapper.py.pre_stalecut`, `results/reconfig_policy.py.pre_stalecut`.

## Symptom
Risk test F2 (`risk_suite/runs/F2_cam_freeze`) froze the sensor relay (timing_relay) from t 50 to 80 s: the depth
camera, rgb, points and /scan. Corrected 07:40: the L2 /lidar/points and the mapper's /imu/data were NOT frozen.
Odometry stayed live. The freeze hit on the 20° side slope. The stack never noticed. It drove **5.5 m at
0.35 then 0.14 m/s**, down the slope exit and into the passage-2 approach, on a map fed only by the lidar. There was
no `no_map` flag and no warning. It then blocked at x 20.83 (clear 0.036 m) and stayed blocked after the sensors came
back, for 125 s, until the run ended.

## Root cause
- `elevation_mapper.publish()` runs on a 4 Hz timer and stamped every map with `now()` (v9 line 887). A map built from
  sensor data 30 s old went out with a fresh stamp.
- `reconfig_policy` measured freshness as the **arrival** time of the map (`t_cells = now` in `on_cells`, then
  `age < map_timeout_s 2.0`). So only a dead mapper ever produced `no_map`.
- Even then, `no_map` was only a flag: with no bins, `decide()` placed no speed cap. Nothing slowed the robot.

## Change
1. **Mapper:** the map's `header.stamp` is now its **data time** (`map_data_stamp()`):
   - It starts from the newest depth or cloud header stamp received. Frames dropped by the rate throttle still count,
     because the sensor is alive.
   - It is capped at the newest input actually fused + `fuse_gap_s` (0.5 s). So failing TF or failing fusion also ages
     the map.
   - With `use_attitude`, it is also capped at the last IMU stamp + `imu_gap_s` (0.5 s). A frozen IMU ages the map too.
   - No map is published until something has been fused.
   - `/elevation_map/stats` gains `input_age_s` (per input) and `map_age_s`.
2. **Policy:** `map_fresh()` returns not fresh when no map has arrived within `map_timeout_s`, **or when
   `now - header.stamp > map_stale_s` (new param, default **1.0 s**; 0 turns the check off)**. When the map is missing or stale:
   - flags `no_map` (+ `map_stale`), reason `map_stale` / `no_map`;
   - speed limit capped at `stale_speed` (new param, default **0.0 = stop**);
   - a warning every 2 s with the age and the cause.
   The existing no-map width rule (never widen without information) still applies.

## Why this way
- **Stamp = data time** is the ROS convention: a message's stamp is when its data was valid. Every consumer can judge
  age with no new topic. The terrain costmap layer already does a TF lookup at the stamp, with a fall-back to the
  latest, so older stamps are safe there.
- An explicit staleness topic would leave the old now() stamp lying to every other consumer.
- `fuse_gap_s` keeps the normal rate throttle (depth fused at 6 Hz, clouds at 5 Hz) from reading as stale.
- Stop rather than creep: with the map and the IMU both frozen, even `v_blind` 0.08 m/s is driving blind on a slope.

## Evidence
- `test_map_freshness.py`, 8 tests: frozen-input simulation with 10 Hz depth, 6 Hz fusion, 100 Hz IMU and 4 Hz map. It
  stays fresh in normal flow; it goes stale ≤ 1.3 s after the freeze and recovers ≤ 0.5 s after it ends; a 0.6 s
  hiccup does not stop the robot; the default is 1.0 s; IMU-only and
  fusion-only freezes age the map; the old now() contract passes a frozen map; missing and silent inputs are reported.
- Existing tests unchanged on an overlay of live + v9 + these files: navigation 10/10, reconfig 50/50 +
  test_reconfig_core ALL OK, description 7/7.
- Sim after install (07:24): F2b (`runs/F2b_cam_freeze_fix`). The camera freeze is now logged ("silent for 2.1 ... 30.1 s").
  The map stayed fresh from the live lidar, so it was correctly not stopped; there were 0 map_stale/no_map rows in the
  whole lap at RTF 0.63, so the 1.0 s gate caused no false stop. The robot recovered at passage 2, 1.9 s after the
  camera came back (F2: stuck 125 s).
- NOT yet exercised in sim: a total freeze where the map really goes stale (all inputs, including the L2). Unit-tested only.
- Open follow-up: while the primary depth camera is silent and the lidar alone feeds the map, add a degraded-mode
  speed cap (v_blind).

## Risks
- **Why 1.0 s, not 0.5 s (main, 07:25).** Data age at the policy is about 0.1–0.4 s in normal flow: input period +
  fusion throttle + a 0.25 s publish period + transport. The combined Yosemite run (RTF about 0.45, heavy clouds) can
  push the mapper lag toward 0.5 s of sim time, so 0.5 s would give stop-go. At 1.0 s a freeze is still caught within
  about 1.3 s. At <= 0.35 m/s that is <= 0.45 m of blind travel, against 5.5 m before the fix. The obstacle stop
  margin is 0.2 m, so a freeze right in front of an obstacle can still use some of that margin. Lower the value only
  after the lag is measured (stats map_age_s); never below 0.3 s.
- The robot no longer drives before the first map (speed 0 until fresh). That is intended.

## Rollback
`./install.sh --rollback`, or `ros2 param set /reconfig_policy map_stale_s 0.0` (data-time check off). The mapper's
stamp change on its own is harmless.
