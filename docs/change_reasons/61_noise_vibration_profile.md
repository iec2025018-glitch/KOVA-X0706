# 61. Sensor noise + vibration: why the drive stalled, two fixes, one switch (31 Dec 2026 - 1 Jan 2027)

> **Note added 1 Jan (audit): all Gazebo driving results on the reconfiguration course, combined Yosemite and meadow courses use the simulator's true position** (`demo_reconf.py` publishes `/odom_gt` and TF from the sim pose; the height map uses it). There is no position estimation in these runs. They also drop sensors: the three IMUs, all ToF (so **no cliff sensing**), the 2D lidar and, except in the meadow runs, the rear camera; the leveller is off. Read every pass/fail below with that in mind.


**Status: the two perception causes are fixed; the noisy drive is still NOT reliable (see Results).**

## Cause (measured)
- The reconf course harness spawns the rover with `drop_sensors:=...,imu_a,imu_b,imu_c` (a speed-up used by the normal
  demo). The 27 Dec "realistic" profile ran its 3-IMU fusion on those three IMUs, so the fusion **never got a sample**
  and every consumer ran with roll = pitch = 0.
- Map snapshots at the stall (x = 16, 20 deg side slope): the elevation map was flat under the robot while the ground
  is tilted 20 deg, an error linear across the track (about +20 cm to -22 cm over +-0.55 m). The planner then saw a
  ditch / obstacle and held `path_blocked`.
- **Updated 31 Dec:** the 27 Dec result "3-IMU fusion: heading swing 6.4 deg instead of 52 deg" (R_reconf_real) is
  not valid as a fusion result, because fusion produced no output in that run.
- With the three IMUs spawned, the estimated roll/pitch follow the true values within about 1.5 deg while driving, and
  the map error on the slope is 1 to 5 cm (clean run: 0.3 to 1.6 cm).
- Second cause (found after the IMU fix): map noise (about 4 cm) made phantom obstacles. At the stall poses of N2 and N7
  the live map said `clear 0.0 m`; with the true heights at the same pose the corridor was clear (0.39 to 0.65 m or
  none). A 5 x 5 median on the height map removed every such block in offline replay of N2, N4 and N7, and a 16 cm
*(1 Jan: no replay script or output was saved, so the offline-replay result is unverified.)*
  test box put into the maps was still seen in every case. A 3 x 3 median, 4 minimum cells or a 3x sigma discount did
  not fix N7.

## Changes (all opt-in; default drive and default sim unchanged)
- `tests/masqiller_tests/realistic_sensors/run_noise.sh` (new, the one switch):
  `run_noise.sh <name> real` = datasheet noise + 3 IMUs spawned + fusion + filter + vibration (medium, 11 Hz soft IMU
  mount, 20 Hz filter) + side-slope speed 0.14 m/s + mapper `height_median` 5. `run_noise.sh <name> clean` = both off.
  It prints `INVALID RUN` if the fusion never received the IMUs.
- `realistic_stack.launch.py`: env `VIB=low|medium|high` adds the vibration model (change 48); unset = as before.
- `vib_filter.py`, `vibration_model.py`: publishers are now reliable, so the reliable subscribers (IMU fusion) can read
  them. Before, a vibration + fusion chain would have received nothing.
- `masqiller_navigation/scripts/elevation_mapper.py`: new parameter `height_median` (default 0 = off, unchanged).
  It smooths the published heights too, so bumps narrower than about 15 cm read lower. Keep that in mind for rocks.
- `tab.py` (new): one-line summary per run.
- `maprec.py` (new): observer that records the elevation map, pose, true and estimated tilt.
- `run_realistic.sh`: kept, marked superseded.

## Results (reconf course, out and back)
Scripted course, two legs. rtf = simulation speed; "old" rows predate the listed fix. N0-N2 ran with 3:1 steering,
N3-N11, C1, C2 with the 5:1 default (change 60; saved 22:15:21 on 31 Dec, after N2's spawn).
N9-N11 and C2 ran with another job's sim on the machine (load about 30, rtf 0.22-0.24, against 0.57-0.74 before).

| run | profile | result | rtf |
|---|---|---|---|
| N0, N1 | noise + vibration, IMUs dropped (old bug) | FAIL: stall x 16 (66 s, 80 s) | 0.60, 0.70 |
| N2 | + IMU fix | FAIL: phantom obstacle x 16 (122 s) | 0.67 |
| N3 | + IMU fix | PASS | 0.67 |
| N4 | + IMU fix | FAIL: slewed 43 deg at x 13.6 on return | 0.65 |
| N5 | + IMU fix | incomplete: time ran out at x 0.8 on return (200 s) | 0.62 |
| N6 | + 0.14 m/s side slopes, 260 s | incomplete: time ran out at x 2.0 on return | 0.63 |
| N7 | same | FAIL: phantom obstacle x 15.6 (158 s) | 0.57 |
| N8 | same | PASS | 0.59 |
| N9 | + height_median 5 (final) | FAIL: slewing on the side slope, ended x 16.8 outbound | 0.24 |
| N10 | final | FAIL: slew 38 deg, stuck at the far end (x 24.3) | 0.22 |
| N11 | final | FAIL: stall x 15.3 (52 s, not path_blocked), yaw 85 deg | 0.23 |
| C1 | noise + vibration off (before height_median code) | PASS | 0.74 |
| C2 | off, with all code changes in | all checks PASS except wild motion (yaw 36 deg), both legs done | 0.23 |

**Final profile: 0 of 3 complete.** ~~With the median, path_blocked rows fell from 1563 (N7) to 4 across N9-N11, so the
phantom obstacles are gone.~~ **[Corrected 1 Jan: the 4 counted only the `branch` column. By the `flags` column: N7 1575 rows, N9 96, N10 0, N11 58, including full stops for "obstacle" at x 15.5–15.7 (N9 t 202–235 s, N11 t 167–172 s). Reduced, not eliminated.]** What is left is the rover slewing on the twisted ramp / 20 deg side slope with a diagonal
lift pattern (for example 80/0/80/0). ~~That is a drive / leveller problem, not solved here.~~ **[Corrected 1 Jan, change 65: the main cause is the solid fork side plate (13 mm above ground) dragging on the twisted ramp and side slope. With the plate collision removed the noise + vibration profile passed 2/2 (independent audit); with the plate cut (change 65) it passed 1/1.]** The clean run C2 slewed too
(36 deg), so it is not only noise; the low rtf may make it worse, which these runs cannot separate.

## Limits
- N9-N11 need repeating on an idle machine before the final profile is judged.
- Vibration amplitudes are estimates (nothing is built or measured). The vibration model shakes the IMUs, the colour
  cameras, the LiDAR cloud and the ToF scans, **not the depth image**.
- The depth camera noise is the simulator's constant 8.1 mm.
- The course has scripted waypoints; Nav2 was not tested with this profile.
- The 3-IMU fusion still does not start if one IMU is missing at power-up, and nothing in the drive stack raises an
  alarm when attitude never arrives (the elevation map silently assumes level).
