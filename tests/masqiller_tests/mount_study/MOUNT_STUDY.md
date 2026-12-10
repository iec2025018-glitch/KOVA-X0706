# masqiller sensor-mount study (11 Dec 2026)

Geometry first (CAD visual meshes of `masqiller_description` through `sensor_audit.Robot`, every width
-0.120 / 0 / +0.108 m, lift 0 / 80 mm, steering 0 / +-90 deg), one headless Gazebo run to confirm.
Sensor suite as of 11 Dec: **RPLIDAR A1M8 2D lidar** (replaces the Unitree L2), **D435i**, **3 x BMI088**, 8 x VL53L1X.
Robot: 14.96 kg, 80 mm wheels, base_link 120 mm + lift above ground, top deck 443 mm, camera cradle top 525 mm.

Scripts (all in this folder): `lidar2d_camera_study.py` (decisions 1, 6), `tof_imu_study.py` (3, 4),
`imu3_study.py` (5), `lidar_study.py` (L2 appendix), `sim/run_mount.sh` + `sim/mount_check.py` (sim check),
`tools/patch_gen.py` (the xacro options, applied to `masqiller_description/tools/gen.py`). Logs: `*.log`, `*.json`.

## Recommendations at a glance

| # | Sensor | Recommendation | Key numbers |
|---|---|---|---|
| 1 | RPLIDAR A1M8 | On a **57 mm spacer at the old L2 spot** (x -60 mm), scan plane **0.535 m** above ground (lift 0) / 0.615 m (lift 80) = 8 mm above the camera cradle top | 360 deg free at every width / lift / steering; minimum plane 0.527 m; a top mount lower than that loses 37 deg (cradle); a bumper mount sees only 50-72 % |
| 2 | RPLIDAR A1M8 | Accept that it is a **wall / post sensor**: everything lower than ~0.53-0.61 m (kerbs, the 250 mm platform, rocks, logs, low furniture tops) is invisible to it | Floor enters /scan within 5 m from 6.1 deg body pitch (lift 0) / 7.0 deg (lift 80), within 12 m from 2.6 / 2.9 deg; a 40 mm step under a wheel pair pitches the body 8.2 deg (floor at 3.7 m) |
| 3 | ToF obstacle | Pitch **4 deg UP** with an **8 x 8 ROI (20 deg)** (lower cone edge 6 deg down); gate by IMU pitch on slope transitions | Floor at 2.01 m (lift 0) / 2.77 m (lift 80), never inside the 1.5 m marking range; was 0.44 / 0.61 m |
| 4 | ToF cliff | **One per wheel, on that wheel's own track** (arm y = wheel y), straight ahead (front) / behind (rear), 60 deg down, **4 x 4 ROI (15 deg)** | Hole under the wheel path detected 0.170 m (lift 0) / 0.203 m (lift 80) before the contact; stop from 0.3 m/s needs 0.094 m (65 ms, 0.6 m/s^2 ramp) / 0.120 m (150 ms): margin 50-109 mm. Current pods never see it |
| 5 | 3 x BMI088 | On a rigid plate at **base_link z +30 mm**, at x 0, y 0 / +30 / -30 mm (A / B / C), A identity, B 90 deg about z, C chip x->z, y->x, z->y | Lever arm from the CoG 25 / 40 / 38 mm (lift 0), 22 / 38 / 36 mm (lift 80); old imu_link 104 mm; >= 284 mm from every drive motor |
| 6 | D435i | Current mount sees the full track width only from **0.61 m (lift 0) / 0.73 m (lift 80)** ahead of the chassis front (FoV bottom + deck corners), then out past 2.5 m. Move it to the chassis front edge and pitch it 30 deg down | Front edge, 30 deg: full track width from 0.32 / 0.37 m to beyond 2.5 m (96-99 % of the 0.3-2 m strip) |

Implemented in the sim as xacro options (defaults unchanged, see "Sim implementation"): `lidar:=2d`,
`imu_config:=triple`, `sensor_mount:=v2` (decisions 3 + 4). The camera move (6) is a CAD change, not implemented.

---

## 1. RPLIDAR A1M8: mount height and position

A1M8 datasheet values (uncalibrated): 360 deg, 0.15-12 m, 8000 samples/s, 5.5 Hz typical (1-10 Hz) = about 1450
samples per turn (0.25 deg), range resolution < 0.5 mm up to 1.5 m, accuracy ~1 % of range up to 3 m, 2 % at 3-5 m,
2.5 % beyond; body 96.8 x 70.3 x 55 mm; scan plane approx. 30-40 mm above the mounting base (no outline drawing in
the repo: 35 mm used, URDF arg `lidar2d_plane_above_mount`).

The scan plane must clear every robot part by at least 1 deg (beam divergence + mounting tolerance). Tallest parts
(base_link z): camera tilt cradle 405 mm, camera yoke 370, E-stop 363, chassis top deck 323, telescopic arms 315.
None of them move with width, lift or steering relative to base_link (the arms and legs stay below the deck).

| Mount (x in base_link) | Minimum scan plane (base_link z) | Above ground, lift 0 / 80 mm | Limiting part |
|---|---|---|---|
| old L2 spot (x -0.06) | 407 mm | **527 / 607 mm** | camera cradle, 149 mm away |
| centre (x 0) | 406 mm | 526 / 606 mm | camera cradle, 93 mm away |
| rear (x -0.12) | 408 mm | 528 / 608 mm | camera cradle, 207 mm away |
| above the camera (x +0.085) | 406 mm | 526 / 606 mm | camera cradle, 45 mm below |

Free azimuth of the scan plane (+-1 deg band; raster of the CAD meshes, all widths, lifts and steering angles):

| Candidate | Plane above ground (lift 0) | Free azimuth | Blocked by |
|---|---|---|---|
| **Top, plane base z 0.415 (recommended)** | **0.535 m** | **100 % at every width / lift / steering** | - |
| Top, plane base z 0.460 | 0.580 m | 100 % | - |
| Top, plane base z 0.380 (below the cradle top) | 0.500 m | 89.7 % (a 37 deg sector ahead lost) | camera cradle, straight ahead |
| Front bumper (x 0.215), plane 0.30 m | 0.30 m | 64.9-72.5 % | arms, arm tips, lift carriages, chassis |
| Front bumper (x 0.215), plane 0.20 m | 0.20 m | 50.3-53.5 % | chassis, telescopic stages |

**Recommendation:** at the old L2 spot (x -0.06, y 0) on a 57 mm spacer, scan plane at base_link z 0.415
(535 mm above ground at lift 0, 615 mm at lift 80), 8 mm above the cradle top (3.8 deg at the cradle). Higher costs
pitch margin (below) for nothing; lower loses the forward 37 deg to the cradle; a low bumper mount sees only half to
three quarters of the circle and still cannot see kerbs.

## 2. RPLIDAR A1M8: what the scan plane sees, and pitch sensitivity

**Seen:** walls, posts, trunks, people, vehicle sides, furniture legs, anything that crosses 0.535-0.615 m.
**Not seen (below the plane):** kerbs (60 mm), steps, the 250 mm platform of `masqiller_test`, rocks and logs, low
boxes, coffee-table tops (0.40-0.45 m), cliffs and holes, ramps. These must come from the D435i (decision 6) ahead
and from the corner ToFs (decisions 3, 4) near the robot. The sim check confirms it: straight ahead, over the kerb at
1.35 m, `/scan` returns the east wall; behind, over the platform, the west wall.

The plane is fixed to the body. On a uniform slope it stays parallel to the ground; where the ground ahead is
tilted against the body (bottom of a ramp, crest, one wheel pair on a step) the floor enters the scan at
d = h / tan(pitch) (figure `fig_lidar2d_pitch.png`):

| Body pitch vs ground ahead | 2 deg | 4 deg | 6 deg | 8 deg | 10 deg | 12 deg | 15 deg | floor inside 5 m from | inside 12 m from |
|---|---|---|---|---|---|---|---|---|---|
| plane 0.535 m (lift 0) | 15.3 | 7.7 | 5.1 | 3.8 | 3.0 | 2.5 | 2.0 m | 6.1 deg | 2.6 deg |
| plane 0.615 m (lift 80) | 17.6 | 8.8 | 5.9 | 4.4 | 3.5 | 2.9 | 2.3 m | 7.0 deg | 2.9 deg |
| (plane 0.30 m, bumper) | 8.6 | 4.3 | 2.9 | 2.1 | 1.7 | 1.4 | 1.1 m | 3.4 deg | 1.4 deg |

Body pitch from a step under one wheel pair (wheelbase 0.281 m): 20 mm -> 4.1 deg, 40 mm -> 8.2 deg,
60 mm (a kerb) -> 12.3 deg, 80 mm -> 16.6 deg. Braking at the 0.6 m/s^2 ramp pitches the body only ~0.6 deg
(spring rate 1910 N/m per wheel). Consequences: climbing a kerb puts a phantom floor arc at 2.4-2.9 m in front
(or behind) for the time the robot is tilted; a 10 deg ramp ahead appears as a wall at 3.0-3.5 m from its foot.
Mitigation in software: drop scan points farther than 0.9 h / tan(|pitch|) on the side that dips (pitch from the
fused IMU, h from the lift), or clear them from the costmap with the D435i ground; with `corner_leveler`
level_body the body stays level over steps but then every uniform slope >= 6 deg shows its rising ground within 5 m.

## 3. ToF obstacle beams (VL53L1X, single zone)

The VL53L1X reports the nearest target in its whole cone; nav2 `tof_layer` marks up to 1.5 m, so the cone's lower
edge must not reach the floor inside 1.5 m at any ride height. Worst case is lift 0 (pod 210 mm above ground):
lower-edge depression <= asin(0.21 / 1.5) = **8.05 deg** (11.15 deg at lift 80). ROI full angle: 16 x 16 SPADs
27 deg, 8 x 8 20 deg, 4 x 4 15 deg (ST UM2555).

| ROI | Pitch (+ = down) | Lower edge | Floor hit lift 0 / 80 | with +2 deg body pitch | Lowest obstacle seen at 0.5 / 1.0 m (lift 0) | (lift 80) |
|---|---|---|---|---|---|---|
| 16x16 27 deg | +15 (current) | 28.5 | **0.44 / 0.61 m** | 0.41 | floor | floor |
| 16x16 27 deg | 0 | 13.5 | 0.90 / 1.24 | 0.79 | 9 / 0 cm | 17 / 5 cm |
| 16x16 27 deg | -8 | 5.5 | 2.19 / 3.03 | 1.61 | 16 / 11 cm | 24 / 19 cm |
| 8x8 20 deg | 0 | 10.0 | 1.21 / 1.67 | 1.01 | 12 / 3 cm | 20 / 11 cm |
| 8x8 20 deg | -2 | 8.0 | 1.51 / 2.08 | 1.21 | 14 / 7 cm | 22 / 15 cm |
| **8x8 20 deg** | **-4** | **6.0** | **2.01 / 2.77** | **1.51** | **16 / 10 cm** | **24 / 18 cm** |
| 4x4 15 deg | 0 | 7.5 | 1.61 / 2.22 | 1.27 | 14 / 8 cm | 22 / 16 cm |
| 4x4 15 deg | -2 | 5.5 | 2.19 / 3.03 | 1.61 | 16 / 11 cm | 24 / 19 cm |

**Recommendation:** pod pitched 4 deg up with an 8 x 8 ROI: no floor inside 1.5 m at any lift, even with 2 deg of
extra nose-down body pitch. (The cone top then reaches 0.46 m at 1 m, so it still covers the band under the lidar
plane.) 4 x 4 at -2 deg is equivalent but has less signal; 16 x 16 needs -8 deg.

**10 deg slope, robot nose-up** (front wheels on the ramp, rear pods looking back at the flat floor; or front pods
at the foot of an up-ramp, the same geometry): the cone tilts 10 deg further toward the floor. With the recommended
mount the floor then appears at 0.76 m. Keeping it outside 1.5 m would need the lower edge 2 deg ABOVE horizontal
(8x8 pod pitched 12 deg up), which hides every obstacle lower than the pod (21-29 cm). So do not solve it with a
static tilt: in the consumer, treat a reading >= 0.9 x the expected floor range h / sin(6 deg + pitch_toward_floor)
(pitch from the fused IMU, h from the lift) as floor. Uniform slopes need nothing (the floor stays parallel).

## 4. ToF cliff beams

Current pods (x +-0.232, y +-0.342 on the arms, yaw +-45 / +-135 deg, 60 deg down, 27 deg): their spot is
0.169 m ahead and **0.181 m outboard** of the wheel contact, footprint y 0.349-0.512 m vs wheel track 0.238 m:
a hole that only lies under the wheel path is never seen (at any width; the pods ride on the arms).

Proposed: one cliff sensor per wheel on that wheel's own track (arm-frame y = wheel y = +-0.070 m, same x +-0.232
and height as the pods: e.g. a bracket on the front face of the LIFT guide block), aimed straight ahead (front
wheels) / straight behind (rear wheels), 60 deg down, 4 x 4 ROI (15 deg). With yaw 0 the spot stays on the wheel
line at every lift. Detection taken conservatively at the near edge of the cone footprint (a single-zone sensor
keeps reading floor while any part of the cone still sees floor). No robot part is inside the new cones at any
width / lift / steering.

| Design (lift 0 / 80 mm) | Sensor height | Spot centre ahead of contact | Near edge ahead (= detection) | Footprint across the track | On the wheel path |
|---|---|---|---|---|---|
| current, yaw 45, 27 deg | 190 / 270 mm | 0.169 / 0.202 m, 0.181 / 0.214 m outboard | - | y 0.349-0.512 m | **no** |
| on track, 60 deg, 27 deg | 190 / 270 | 0.201 / 0.247 | 0.148 / 0.171 | 0.177-0.299 / 0.151-0.325 | yes |
| **on track, 60 deg, 15 deg (rec.)** | 190 / 270 | 0.201 / 0.247 | **0.170 / 0.203** | 0.207-0.269 / 0.194-0.282 | yes |
| on track, 50 deg, 15 deg | 190 / 270 | 0.251 / 0.318 | 0.212 / 0.263 | 0.201-0.275 / 0.186-0.290 | yes |

Stopping distance from 0.3 m/s = v t + v^2 / 2a:

| Latency t | Decel a | Stop distance | Margin, rec. design lift 0 / 80 | Max speed for a 20 mm margin, lift 0 |
|---|---|---|---|---|
| 65 ms (sensor 33 + driver + control, P5) | 0.6 m/s^2 (driver ramp) | 94 mm | **76 / 109 mm** | 0.39 (lift 80: 0.43) m/s |
| 150 ms (worst: 2 x 33 ms budget + transport + costmap + driver) | 0.6 | 120 mm | 50 / 83 mm | 0.34 (0.39) m/s |
| 65 ms | 2.0 m/s^2 (E-stop bypassing the ramp) | 42 mm | 128 / 161 mm | 0.66 (0.74) m/s |
| 150 ms | 2.0 | 68 mm | 102 / 135 mm | 0.53 (0.61) m/s |

Notes: 60 deg is kept over 50 deg because a 10 deg crest (ground falling away under the sensor) lengthens the
reading by 22 mm at 60 deg (32 mm at lift 80) vs 37 mm at 50 deg, against the 50 mm `cliff_drop` threshold.
The 15 deg ROI narrows the footprint to 62 mm (lift 0), so a hole about one tyre-width wide is detected (27 deg:
122 mm). Strafing (wheels at 90 deg) is not covered by these four: the lateral wheel path is seen only by the D435i
when it faces that way; keep strafe speed low or add side cliff sensors if strafing over unknown ground matters.

## 5. IMU: three BMI088 for cross-comparison

The coordinator's fusion node merges `/imu/{a,b,c}/data` into `/imu/data`; here only the mount and the sim sensors.

**Placement:** a rigid plate on the chassis floor plate at base_link z +30 mm (the CoG moves from base_link z
54.9 mm at lift 0 to 8.5 mm at lift 80; +30 mm is the middle), at x 0 and y 0 / +30 / -30 mm (side by side, 30 mm
pitch for breakout boards, not stacked). Not on the under-tray (old imu_link, z -49.5 mm: 104 mm below the CoG and
on a part that can flex). The BMI088 has no magnetometer, so motor fields do not matter; distance from the motors
still helps against vibration: nearest drive motor 284-301 mm, steering module 221-246 mm,
lift lead screw 329-356 mm, E-stop 344-367 mm.

**Orientation** (each body axis measured by a different chip axis on each unit; decorrelates axis-specific bias and
scale errors):

| Unit | Frame | xyz (base_link, m) | rpy (rad) | chip x / y / z measure body |
|---|---|---|---|---|
| A | imu_a_link | 0, 0, 0.030 | 0, 0, 0 | x / y / z |
| B | imu_b_link | 0, +0.030, 0.030 | 0, 0, pi/2 | y / -x / z |
| C | imu_c_link | 0, -0.030, 0.030 | 0, -pi/2, -pi/2 | z / x / y |

**Lever arm from the CoG** (any width; rigid-body acceleration error a = alpha x r + w x (w x r); gyro rates are the
same everywhere on a rigid body, so only accelerometers and accelerometer-aided attitude are affected):

| Unit | r lift 0 (mm) | abs | r lift 80 (mm) | abs | yaw 2 rad/s | roll/pitch 1 rad/s | bump 20 rad/s^2 (roll) |
|---|---|---|---|---|---|---|---|
| A | (-0.9, 1.4, -24.9) | 24.9 | (-0.9, 1.4, 21.5) | 21.5 | 0.007 m/s^2 | 0.025 | 0.50 m/s^2 |
| B | (-0.9, 31.4, -24.9) | 40.0 | (-0.9, 31.4, 21.5) | 38.0 | 0.126 | 0.034 | 0.80 |
| C | (-0.9, -28.6, -24.9) | 37.9 | (-0.9, -28.6, 21.5) | 35.8 | 0.115 | 0.032 | 0.76 |
| old imu_link | (-0.9, 1.4, -104.4) | 104.4 | (-0.9, 1.4, -58.0) | 58.1 | 0.007 | 0.104 | 2.09 |

The B / C offsets are known constants (from TF): the fusion node should remove w x (w x r) and alpha x r before
comparing accelerometers (otherwise B and C disagree by up to 0.13 m/s^2 in a 2 rad/s spin).

**Sim noise** (BMI088 datasheet, per sample at 200 Hz = density x sqrt(200)): gyro 0.014 deg/s/rtHz -> 3.46e-3
rad/s; bias instability 2 deg/h -> Gauss-Markov drift (dynamic_bias_stddev 6.6e-7, tau 500 s, the A8 convention);
offset +-1 deg/s -> constant `<mean>` per axis, drawn once in gen.py with seed 1 / 2 / 3 for A / B / C (in each chip
frame). Accel 175 ug/rtHz -> 0.0243 m/s^2; offset +-20 mg -> 0.196 m/s^2 (1 sigma) drawn the same way; accel drift
0.1 mg class value (not in the datasheet), tau 300 s. White noise and drift come from gz's random stream, different
draws per sensor. The turn-on offsets are fixed per build (regenerate gen.py with other seeds for other draws).

## 6. D435i: does it see the ground 0.3-2 m ahead?

It is now the only sensor that sees kerbs, steps and holes from a distance. Ground points from the chassis front
(x 0.20 m) to 2.5 m ahead, across the wheel track +-40 mm; occlusion by every robot part (camera's own cradle
excluded); depth 87 x 58 deg, colour 69 x 42 deg.

| Camera | Lift | Centre line seen from | Whole track width seen | 0.3-2 m strip seen (depth / colour) | of it hidden by the robot (depth) |
|---|---|---|---|---|---|
| **current** (x 0.102, 506 mm, 15 deg down) | 0 | 0.54 m | 0.61 m (0.55 at width -0.120) | 85 / 82 % | 8 % |
| current | 80 mm | 0.64 m | 0.73 m (0.65) | 79 / 76 % | 9 % |
| current, pitched 25 deg | 0 / 80 | 0.32 / 0.39 m | 0.61 / 0.73 m | 87 / 85 %, 81 / 79 % | 13 / 17 % |
| at the chassis front edge (x 0.215), 15 deg | 0 / 80 | 0.54 / 0.63 m | 0.54 / 0.63 m | 86 / 75 %, 81 / 69 % | 0 |
| at the front edge, 25 deg | 0 / 80 | 0.39 / 0.45 m | 0.39 / 0.45 m | 95 / 88 %, 91 / 83 % | 0 |
| **at the front edge, 30 deg** | 0 / 80 | **0.32 / 0.37 m** | **0.32 / 0.37 m** | **99 / 92 %, 96 / 89 %** | 0 |

(distances measured ahead of the chassis front edge, x = 0.20 m)

**Answer: not the first 0.3-0.6 m.** Beyond 0.61 m (lift 0) / 0.73 m (lift 80) ahead of the chassis front the
whole track width is seen out past 2.5 m (and the horizon is in the image), at every width. Nearer than that the
ground is cut off by the bottom of the 58 deg depth FoV (centre line from 0.54 / 0.64 m) and, at the sides of the
track, by the front corners of the chassis deck (8-9 % of the 0.3-2 m strip; checked with exact ray-mesh
intersection, not only the raster). Pitching the camera down at its current place only helps the centre line (the
deck corners stay in the way: full track still from 0.61 / 0.73 m). **Recommendation:** move the D435i forward to
the deck front edge (about +112 mm in x) and pitch it 30 deg down: full track width from 0.32 m (lift 0) / 0.37 m
(lift 80) to beyond 2.5 m, 96-99 % of the 0.3-2 m strip in the depth image, top of the image still at the horizon
(-1 deg). 25 deg is the compromise if more far field is wanted (0.39 / 0.45 m). CAD change; not in the sim option.
Until then the 0.3-0.6 m band ahead is covered only by the corner ToFs (obstacle cones from ~0.2 m, cliff spots
0.17-0.25 m ahead of each wheel).

## Sim implementation

`masqiller_description` xacro (generated by `tools/gen.py`; patched by `tools/patch_gen.py` here, so a
regeneration keeps the options). All defaults reproduce the previous URDF exactly (diffed with and without
`sim:=true`). Launches that do not pass the args (`swerve_sim_env/spawn_masqiller.launch.py` passes only `sim` and
`rigid_suspension`) can set them by environment: `MASQILLER_LIDAR=2d MASQILLER_IMU_CONFIG=triple MASQILLER_SENSOR_MOUNT=v2`.

| Arg | Values | Effect |
|---|---|---|
| `lidar` | `l2` (default) / `2d` | 2d: no L2 mesh or sensor, `laser_link` at (lidar2d_x, 0, lidar2d_plane_z) = (-0.06, 0, 0.415), A1M8 box + spacer visuals, gpu_lidar `lidar_2d` 1 ray x `lidar2d_samples` 1450 at `lidar2d_rate` 5.5 Hz, 0.15-12 m, resolution 0.5 mm, gaussian sigma `lidar2d_noise` 0.02 m -> gz `scan` -> ROS `/scan` (LaserScan, frame laser_link). `lidar_link` stays as an unused frame. |
| `imu_config` | `single` (default) / `triple` | triple: `imu_{a,b,c}_link` + gz IMUs `imu_{a,b,c}` at 200 Hz with BMI088 noise -> `/imu/{a,b,c}/data`; the single `imu` sensor (`/imu/data`) is left out (the fusion node publishes `/imu/data`); `imu_link` frame kept. |
| `sensor_mount` | `v1` (default) / `v2` | v2: obstacle ToF pitch -4 deg, grid +-0.1745 rad (20 deg); cliff ToFs at arm y = wheel y, yaw 0 / pi, pitch 60 deg, grid +-0.1309 rad (15 deg). Frame names unchanged. |

`config/gz_bridge.yaml` gained `/scan` and `/imu/{a,b,c}/data` entries (idle when the sensors are absent).
1450 samples were kept (not 720): a single-ray gpu_lidar is far cheaper than the L2's 32 x 360 it replaces
(RTF in the check run below). gz cannot make the noise range-proportional: 0.02 m = 1 % at 2 m (too high near the
robot, too low beyond 2 m); a relay node would be needed for 1 % / 2 % / 2.5 % of range.
`tof_to_cloud.py` (masqiller_navigation) still assumes +-0.2356 rad for its 5 rays; with cone-min output all five
ranges are equal, so only the projected height of the outer rays is slightly off with v2.

Real robot (`masqiller_bringup`): `config/sensors/lidar_rplidar_a1.yaml` + `launch/sensors/lidar_rplidar_a1.launch.py`
(rplidar_ros `rplidar_node` or sllidar_ros2 `sllidar_node`, /dev/ttyUSB0 @ 115200, frame laser_link,
angle_compensate, scan_mode Standard; raises a clear error when no driver is installed). `sensors.launch.py` and
`bringup.launch.py`: `lidar:=rplidar_a1` (default) | `l2` | `none`; bringup maps it to the URDF (`lidar:=2d`
unless l2).

### Sim check (headless, masqiller_test world, robot at (0, 0) yaw 0, ROS_DOMAIN_ID 98)

__SIMCHECK__

## Appendix: Unitree L2 options (obsolete since 11 Dec, kept for reference)

__L2APPENDIX__
