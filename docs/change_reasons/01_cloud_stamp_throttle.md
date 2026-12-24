# 01: Lidar cloud throttle uses the cloud's own time stamp, not the wall clock

| | |
|---|---|
| Component | `masqiller_navigation/scripts/elevation_mapper.py`, `on_cloud()` |
| When | 24/25 Dec, about 00:04. The live file's mtime at the next backup (`.pre_zalign`) is 00:04:26. The exact install time was not recorded. It shipped as part of grass fix v3. |
| Status | **Live** |
| Backup | `~/swerve_metrics/masqiller_tests/results/elevation_mapper.py.pre_cloudtime` |

## Symptom
- The mapper throttled the depth camera on sim time, since the `.pre_simtime` change on 24 Dec. The 3D lidar path
  (`on_cloud`) still throttled on `time.monotonic()`. Two notes record this: the grass agent's state note
  (`grassfix/STATE.txt`, 23:25: "on_cloud's cloud_rate throttle still uses time.monotonic"), and the RTF agent's report
  (PROGRESS_LOG 24 Dec 00:04: "5 Hz needs the on_cloud sim-time fix").
- Wall-clock throttling makes the map depend on the real-time factor (RTF). An earlier run pair shows how big this
  effect is, but it measured the old *depth* throttle, not this exact code. That is risk suite row **c0**: f0 at RTF
  0.54 vs f4 at RTF 0.23, same code and identical up to 50 s, reached x 6/9/12 m at 15.1/20.8/34.3 s vs
  9.8/15.3/22.3 s sim.
- No run isolates the cloud throttle alone. Not recorded.

## Root cause
`cloud_rate` (default 5.0 clouds/s per topic) was enforced against wall time. At RTF < 1 one wall second covers less
than one sim second. So a 10 Hz lidar (10 clouds per sim second) had more of its frames fused per sim second as RTF fell.
The result was more fusion, more CPU per sim second and a different map at different machine loads.

## What was changed
`on_cloud()` (diff `.pre_cloudtime` → `.pre_zalign`, +6/−2 lines):
- `now` is now `Time.from_msg(m.header.stamp)` in seconds, the cloud's stamp (sim time in simulation), as `on_depth` already did.
- If a stamp is more than 1 s *before* the last accepted one (a sim reset or clock jump back), that topic's memory is cleared.
- The comparison has a 1 ms tolerance (`< 1/cloud_rate − 1e-3`). At 5/s with a 10 Hz lidar the accepted spacing is
  exactly 0.2 s, and float jitter would otherwise drop every other accepted frame.

## Why this way
- **The stamp, not the node clock.** This is the same rule as the existing depth path, so the two sensors fused into
  one map follow one time base. The stamp is the measurement time. The node clock is when the callback runs, and that
  lags under load, which is exactly the case being fixed.
- **Keep throttling instead of fusing every frame.** At 10 Hz the L2 would double the mapper CPU. The elevation mapper is
  already the largest Python CPU user in Yosemite (0.85 CPU-s per sim-s, `rtf_work/results/y1_full.txt`).
- **Reset detection.** Without it, a sim restart in the same process (stamps jump back to ~0) would block every cloud
  until sim time passed the old stamp.

## Evidence
- Risk suite **c1**: R4 (base, RTF 0.308) vs R5 (lean, RTF 0.332). Lap-1 arrival at x 3..24 m agrees within
  0.1–2.7 sim s, width RMS 21.9 mm (tol 25), lift RMS 8.7 (tol 10). Both runs include this change. The RTF difference
  between them is small, so this is weak evidence of RTF invariance at large RTF ratios.
- No before/after A/B of this change alone was recorded.

## Side effects and risks
- A driver that publishes zero or frozen stamps would get only one cloud fused and then none. Gazebo stamps are fine.
  On the real robot, check that the Unitree L2 driver stamps each cloud.
- Fused-cloud count per sim second is now constant (≤ 5/s), so CPU per sim second no longer rises as RTF falls.

## How to roll back
Copy `~/swerve_metrics/masqiller_tests/results/elevation_mapper.py.pre_cloudtime` back. Note that this backup is
older than all later mapper changes (z-align, lift compensation, anchor, zbase), so a plain copy removes those too.
To remove only this change, revert the hunk in `on_cloud()` by hand.
