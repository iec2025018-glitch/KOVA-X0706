# 64. Corrections to data and result claims (audit of 1 Jan 2027)

An independent audit checked the reports against raw data. Each finding was rechecked before anything was changed.
Old text is kept, struck through, beside each correction.

| # | Was | Is | Why |
|---|---|---|---|
| A1 | Gazebo ditch / stuck skill results compared with MuJoCo; "ditch unaffected by realistic sensors" | Withdrawn | The runs had no terrain scan. Two causes: lidar and cameras dropped with no mapper, and the ditch / stuck worlds have no Sensors system, so nothing could have rendered |
| A2 | Course results with no mention of position or sensors | Note added | Position is the simulator's true pose; three IMUs, ToF (no cliff sensing), 2D lidar and mostly the rear camera dropped; leveller off |
| A3 | Rolling baseline, 60 mm pothole: "—" | 95 % (n = 200) | The value is in `paper_pothole_episodes.csv` |
| A4 | IMU speed check "0.30 vs 0.30" | 0.29 vs 0.30, pitch removed | Saved outputs said 0.365: the check did not remove gravity leaking into x as the body pitches (up to 1.3 deg). The IMU is right; `analyze.py` fixed |
| A5 | "555 only: slope 52/44, side 86/56, kerbs 88/94" | 65/47, 85/56, 97/94 (n = 34) | The old figures were all three motors. Seed 777: 47/44, 65/56, 97/94 |
| A6 | "Phantom obstacles are gone" | Reduced | `flags` column: N9 96 rows, N11 58, with full stops |
| A7 | Ablation times 134 / 150 / 168, reactive 150 | 196 / 150 / 165, reactive 166 | Recomputed from `events.jsonl` and `analysis.txt` |
| A8 | "Climbs the 40 + 60 mm kerbs" still stated in three places | Struck | Already withdrawn on 26 Dec |
| A9 | Climb ranges 7–14, 3–4 deg; "model optimistic for GM37" | 1.0–14.3, 2.4–3.8; pessimistic for the 160 rpm at 0.5 m/s | Worst rows were left out |
| A10 | Grass "first time both legs finished" alone | Later failures listed | `Y2b_meadow_v9_rep2`, `Y2b_meadow_mapfix` failed |
| A11 | Stuck matrix success / total | Escaped / trapped added | Totals include trials that never trapped |
| A12 | All sensor figures credited to `result_final.txt` | Noise-off figures credited to `result_default.txt` | |

Weak items (B): the change-61 offline replay has no saved script or output (marked unverified); the sensor-job "50 before" count was
not saved (marked); "battery hold within 50 ms" cannot be resolved by a 2 Hz log (marked); the 27 Dec realistic-sensor conclusion is
n = 1 per setting under load (marked). The LiDAR "median 3 cm, worst 1.4 m" was recomputed and holds
(`sensor_audit/result_unmatched.txt`).

## A1 rerun

Tests: `masqiller_tests/rlscan_rerun/` (copies of the 26 Dec scripts; originals unchanged). A trial aborts if the policy gets no scan.
The queue's failed first attempts are kept in `attempt1..8_*` with their causes: wrong mapper executable name; no Sensors system in
the world; IMU delayed past 0.5 s by the depth-cloud bridge; terrain under the wheels not yet mapped after a teleport; a guard
that aborted on a late blind step; the runner falling back to wheel-odometry position (it would have sampled the map 7 m away);
an orphaned harness sharing the ROS domain. A blind start still appeared when lane 150 followed lane 80 in the same sim; the cause
was not found, so each lane runs in its own sim.
The working setup differs from the product defaults: lidar-only height map with `lidar_post:=rear`, depth camera dropped, ground-truth
position, a 0.6 m run-up, `runner_wrap.py` (position from one source only), `stale_s:=1.5`, stepper lifts and 3:1 steering (as on 26 Dec).

Results (1 Jan, `rlscan_rerun/final/`, 3 trials per cell, one run each):

| Ditch | Policy | With height map | Blind (no map) |
|---|---|---|---|
| 80 mm | GPU | 3 of 3 | 3 of 3 |
| 80 mm | CPU (`mt`) | 3 of 3 | 3 of 3 |
| 150 mm | GPU | 0 of 3 (2 false "succeeded") | 0 of 3 (0 false) |
| 150 mm | CPU (`mt`) | 0 of 3 (3 false) | 0 of 3 (3 false) |

So with a height map neither policy crosses 150 mm in Gazebo, against 91-96 % for the GPU policy over MuJoCo's range of ditch widths (not a like-for-like width): the ditch skill
does **not** transfer. At 80 mm the map makes no difference (the wheel can bridge it). The skill's "succeeded" comes from odometry
and was false every time it was reported at 150 mm (8 times in 12 trials).
The GPU 150 mm map-fed cell is from a run of that lane alone (`probe_d150_gpu_map1/`).

Stuck wheel with map: **inconclusive, no replacement number.** GPU policy: 1 of 16 drives trapped a wheel; it did not get out, the skill reported
success anyway, and 11 of 37 status messages had no terrain scan. CPU policy: the run aborted (blind from the start). The old
Gazebo stuck figures stay withdrawn; the test needs a trap that catches the wheel reliably.

Also found in the runner (not changed here): if `/odometry/filtered` is more than 0.3 s late it takes position from `/odom`,
which is in a different frame from the height map, and samples terrain in the wrong place. Right after start-up, before the rover has moved, there is no mapped ground under its wheels, so a policy called then
gets an all-zero scan. Not fixed.
