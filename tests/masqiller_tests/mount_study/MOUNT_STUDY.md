# masqiller sensor-mount study (11 Dec 2026)

Geometry first (CAD visual meshes of `masqiller_description` through `sensor_audit.Robot`, every width
-0.120 / 0 / +0.108 m, lift 0 / 80 mm, steering 0 / +-90 deg), one headless Gazebo run to confirm.
Sensor suite as of 11 Dec: **RPLIDAR A1M8 2D lidar** (replaces the Unitree L2), **D435i** (front), **rear wide camera**
(IMX219, 160 deg lens), **3 x BMI088**, 8 x VL53L1X. Electronics: Jetson Orin Nano Super devkit, Teensy 4.1,
2 x Pololu Dual VNH5019, 3S LiPo. Everything is sim only for now.
Robot: 14.96 kg, 80 mm wheels, base_link 120 mm + lift above ground, top deck 443 mm (lift 0).

**The recommended mount ("v2") is now the sim default** (`sensor_mount:=v2`); the CAD mount stays available as
`sensor_mount:=v1`, which reproduces the pre-study URDF byte for byte.

Scripts (all in this folder): `lidar2d_camera_study.py` (1, 6 with the v1 camera), `v2_camera_study.py` (1, 6, 7 with
the v2 camera), `tof_imu_study.py` (3, 4), `imu3_study.py` (5), `free_space_study.py` + `electronics_study.py` (8),
`lidar_study.py` (L2 appendix), `sim/run_mount.sh` + `sim/mount_check.py` (sim check), `tools/patch_gen.py` (the
xacro options, applied to `masqiller_description/tools/gen.py`). Logs: `*.log`, `*.json`.

## Recommendations at a glance

| # | Sensor | Recommendation | Key numbers |
|---|---|---|---|
| 1 | RPLIDAR A1M8 | On a **62 mm spacer at the old L2 spot** (x -60 mm), scan plane base_link z 0.420 = **0.540 m** above ground (lift 0) / 0.620 m (lift 80), over the camera cradle | 360 deg free at every width / lift / steering; minimum plane 0.534 / 0.614 m (cradle top, v2 camera pose, 1 deg margin); a lower top mount loses the forward 37 deg; a bumper mount sees only 50-72 % |
| 2 | RPLIDAR A1M8 | Accept that it is a **wall / post sensor**: everything lower than ~0.54-0.62 m (kerbs, the 250 mm platform, rocks, logs, low furniture tops) is invisible to it | Floor enters /scan within 5 m from 6.2 deg body pitch (lift 0) / 7.1 deg (lift 80), within 12 m from 2.6 / 3.0 deg; a 40 mm step under a wheel pair pitches the body 8.2 deg (floor at 3.8 m) |
| 3 | ToF obstacle | Pitch **4 deg UP** with an **8 x 8 ROI (20 deg)** (lower cone edge 6 deg down); gate by IMU pitch on slope transitions | Floor at 2.01 m (lift 0) / 2.77 m (lift 80), never inside the 1.5 m marking range; was 0.44 / 0.61 m |
| 4 | ToF cliff | **One per wheel, on that wheel's own track** (arm y = wheel y), straight ahead (front) / behind (rear), 60 deg down, **4 x 4 ROI (15 deg)** | Hole under the wheel path detected 0.170 m (lift 0) / 0.203 m (lift 80) before the contact; stop from 0.3 m/s needs 0.094 m (65 ms, 0.6 m/s^2 ramp) / 0.120 m (150 ms): margin 50-109 mm. Current pods never see it |
| 5 | 3 x BMI088 | On a rigid plate at **base_link z +30 mm**, at x 0, y 0 / +30 / -30 mm (A / B / C), A identity, B 90 deg about z, C chip x->z, y->x, z->y; Teensy 4.1 next to it (SPI runs < 15 cm) | Lever arm from the CoG 25 / 40 / 38 mm (lift 0), 22 / 38 / 36 mm (lift 80); old imu_link 104 mm; >= 284 mm from every drive motor; motor drivers and Jetson kept away (section 8) |
| 6 | D435i | **At the top-deck front edge** (+112.5 mm x, camera_link x 0.215), **pitched 30 deg down** (cradle and yoke move with it) | Full track width seen from 0.32 m (lift 0) / 0.37 m (lift 80) ahead of the chassis front to beyond 2.5 m, 99 / 96 % of the 0.3-2 m strip in depth (colour 92 / 89 %), no robot part in the image; was from 0.61 / 0.73 m |
| 7 | Rear camera | **IMX219 with a 160 deg lens on the Jetson CSI port**, rear face centre (x -0.212, base z 0.300 = 0.42 / 0.50 m above ground), **pitched 20 deg down** | Full track width behind the robot from 0.18 m (lift 0) / 0.22 m (lift 80) behind the rear face to beyond 2.5 m, 100 % of the 0.3-2 m strip, no robot part in the image, 108 mm below the lidar plane (no occlusion). The Pi Camera Module 3 Wide (102 deg) at its best pose: from 0.22-0.38 m |
| 8 | Electronics | **Jetson Orin Nano devkit on the deck rear centre**, **2 x VNH5019 on the deck front corners**, **Teensy 4.1 beside the BMI088 plate**, **3S 2200 mAh LiPo in the under-tray centre pocket** (5000 mAh only fits a side pocket, y -98 mm) | Inside the chassis only the under-tray and the IMU-plate level are free (the telescopic width stages fill the rest); the deck carries the boards below the lidar keep-out (base z 0.400). Jetson / drivers 297 / 322 mm from the IMU plate (surface to surface), SPI runs 30-60 mm; all masses +0.42 kg, CoG +3-5 mm up, lever arms 28 / 42 / 40 mm (lift 0) |

Implemented in the sim as xacro options, **v2 is the default** (see "Sim implementation"): `sensor_mount:=v2` turns on
3 + 4 + 6, and with the other args at `auto` also the 2D lidar (1), three BMI088 (5, plus the legacy `/imu/data`) and
the rear camera (7). `electronics:=true` adds the masses of 8. `sensor_mount:=v1` gives back the CAD robot.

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
| **old L2 spot, v2 camera** (cradle at the deck front edge, 30 deg) | **414 mm** | **534 / 614 mm** | camera cradle top (410 mm), 263 mm away |

Free azimuth of the scan plane (+-1 deg band; raster of the CAD meshes, all widths, lifts and steering angles):

| Candidate | Plane above ground (lift 0) | Free azimuth | Blocked by |
|---|---|---|---|
| Top, plane base z 0.415 (v1 camera) | 0.535 m | 100 % at every width / lift / steering | - |
| **Top, plane base z 0.420 (recommended, v2 camera)** | **0.540 m** | **100 % (>= 1 deg over every part)** | - |
| Top, plane base z 0.460 | 0.580 m | 100 % | - |
| Top, plane base z 0.380 (below the cradle top) | 0.500 m | 89.7 % (a 37 deg sector ahead lost) | camera cradle, straight ahead |
| Front bumper (x 0.215), plane 0.30 m | 0.30 m | 64.9-72.5 % | arms, arm tips, lift carriages, chassis |
| Front bumper (x 0.215), plane 0.20 m | 0.20 m | 50.3-53.5 % | chassis, telescopic stages |

**Recommendation:** at the old L2 spot (x -0.06, y 0) on a 62 mm spacer from the top deck, scan plane at base_link
z 0.420 (540 mm above ground at lift 0, 620 mm at lift 80): 10 mm over the moved camera cradle's top (2.2 deg at
263 mm), 6 mm over the 1 deg criterion, and still free with the v1 camera. Higher costs pitch margin (below) for
nothing; lower loses the forward 37 deg to the cradle; a low bumper mount sees only half to three quarters of the
circle and still cannot see kerbs. Nothing else on the deck may reach base z 0.400 (keep-out used in section 8).

## 2. RPLIDAR A1M8: what the scan plane sees, and pitch sensitivity

**Seen:** walls, posts, trunks, people, vehicle sides, furniture legs, anything that crosses 0.540-0.620 m.
**Not seen (below the plane):** kerbs (60 mm), steps, the 250 mm platform of `masqiller_test`, rocks and logs, low
boxes, coffee-table tops (0.40-0.45 m), cliffs and holes, ramps. These must come from the D435i (decision 6) ahead
and from the corner ToFs (decisions 3, 4) near the robot. The sim check confirms it: straight ahead, over the 60 mm kerb at
1.35 m, and behind, over the 250 mm platform, `/scan` returns nothing (no wall in that world within 12 m), while the
two 0.8 m posts are measured to 1 mm.

The plane is fixed to the body. On a uniform slope it stays parallel to the ground; where the ground ahead is
tilted against the body (bottom of a ramp, crest, one wheel pair on a step) the floor enters the scan at
d = h / tan(pitch) (figure `fig_lidar2d_pitch.png`):

| Body pitch vs ground ahead | 2 deg | 4 deg | 6 deg | 8 deg | 10 deg | 12 deg | 15 deg | floor inside 5 m from | inside 12 m from |
|---|---|---|---|---|---|---|---|---|---|
| plane 0.540 m (lift 0) | 15.5 | 7.7 | 5.1 | 3.8 | 3.1 | 2.5 | 2.0 m | 6.2 deg | 2.6 deg |
| plane 0.620 m (lift 80) | 17.8 | 8.9 | 5.9 | 4.4 | 3.5 | 2.9 | 2.3 m | 7.1 deg | 3.0 deg |
| (plane 0.30 m, bumper) | 8.6 | 4.3 | 2.9 | 2.1 | 1.7 | 1.4 | 1.1 m | 3.4 deg | 1.4 deg |

Body pitch from a step under one wheel pair (wheelbase 0.281 m): 20 mm -> 4.1 deg, 40 mm -> 8.2 deg,
60 mm (a kerb) -> 12.3 deg, 80 mm -> 16.6 deg. Braking at the 0.6 m/s^2 ramp pitches the body only ~0.6 deg
(spring rate 1910 N/m per wheel). Consequences: climbing a kerb puts a phantom floor arc at 2.5-2.9 m in front
(or behind) for the time the robot is tilted; a 10 deg ramp ahead appears as a wall at 3.1-3.5 m from its foot.
(The figure was drawn for the 0.535 / 0.615 m plane; 5 mm higher changes it by < 1 %.)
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

The coordinator's fusion node (`imu_fusion.py`) merges `/imu/{a,b,c}/data` into `/imu/data_fused`; here only the
mount and the sim sensors. With v2 the legacy single IMU (`imu_link`, `/imu/data`) is still simulated next to the
three BMI088 (`imu_config:=triple`), so existing consumers keep working; `imu_config:=triple_only` removes it once the
fusion output replaces `/imu/data`. The Teensy 4.1 sits beside the plate (section 8).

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
| **at the front edge, 30 deg (v2, default)** | 0 / 80 | **0.32 / 0.37 m** | **0.32 / 0.37 m** | **99 / 92 %, 96 / 89 %** | 0 |

The v2 row was re-checked with the yoke and tilt cradle carried rigidly with the camera (`v2_camera_study.py`):
identical at every width (-0.120 / 0 / +0.108), colour image full track from 0.43 / 0.49 m, no robot part anywhere
in the depth or colour image.

(distances measured ahead of the chassis front edge, x = 0.20 m)

**Answer with the CAD mount: not the first 0.3-0.6 m.** Beyond 0.61 m (lift 0) / 0.73 m (lift 80) ahead of the
chassis front the whole track width is seen out past 2.5 m (and the horizon is in the image), at every width. Nearer
than that the ground is cut off by the bottom of the 58 deg depth FoV (centre line from 0.54 / 0.64 m) and, at the
sides of the track, by the front corners of the chassis deck (8-9 % of the 0.3-2 m strip; checked with exact ray-mesh
intersection, not only the raster). Pitching the camera down at its current place only helps the centre line (the
deck corners stay in the way).

**v2 (default):** the D435i sits at the deck front edge (camera_link (0.215, 0, 0.386) in base_link, 112.5 mm forward
of the CAD spot) pitched 30 deg down: full track width from 0.32 m (lift 0) / 0.37 m (lift 80) to beyond 2.5 m,
96-99 % of the 0.3-2 m strip in the depth image, top of the depth image still 1 deg above the horizon, colour image
from 0.43 / 0.49 m. 25 deg would be the compromise if more far field is wanted (0.39 / 0.45 m). The USB 3 cable runs
~0.35 m back to the Jetson (section 8). In the sim the CAD yoke + cradle visuals move with the camera; their mass
(0.17 kg) stays in base_link's CAD inertial (< 2 mm CoG shift). CAD change for the real robot.

## 7. Rear camera

Sim only for now. Candidates on the rear face centre (x -0.212, just behind the chassis rear face at -0.200, below the
deck), ground from the rear face to 2.5 m behind it across the track +-40 mm, occlusion by every robot part
(`v2_camera_study.py`; all widths, lift 0 / 80):

| Camera | Pose (base z, pitch) | Whole track width seen from (behind the rear face, lift 0 / 80) | 0.3-2 m strip | Robot in image |
|---|---|---|---|---|
| Pi Camera Module 3 Wide, 16:9 (102 x 67 deg) | 0.300, 20 deg | 0.33 / 0.38 m | 98 / 95 % | 0 |
| Pi Camera Module 3 Wide, 16:9 | 0.300, 30 deg | 0.22 / 0.26 m | 100 % | 0 |
| Pi Camera Module 3 Wide, 4:3 crop (83 x 67 deg) | 0.300, 30 deg | 0.22-0.28 / 0.26-0.30 m | 100 % | 0 |
| IMX219 160 deg lens, sim pinhole 112 x 96 deg | 0.300, 15 deg | 0.23 / 0.27 m | 100 % | 0 |
| **IMX219 160 deg lens, sim pinhole 112 x 96 deg** | **0.300, 20 deg** | **0.18 / 0.22 m** | **100 %** | **0** |
| IMX219 160 deg lens | 0.300, 30 deg | 0.10 / 0.12 m | 100 % | 0 |
| (z 0.250 rows: 10-40 mm nearer, the same coverage; see `v2_camera.log`) | | | | |

**Choice: IMX219 with a 160 deg (diagonal) lens on the Jetson's CSI port**, as the coordinator proposed: native on
the Jetson (no IMX708 driver work), and the wider vertical field (~96 deg) gives both the near ground (from 0.18 m)
and the far field (top of the image 28 deg above the horizon at 20 deg pitch). A second D435i is not worth it: it
would add ~0.3 m of near-field blind zone behind (its 58 deg depth FoV from 0.42 m height), 72 g, a second USB 3
stream on the Jetson, and nothing behind the robot needs metric depth that the 2D lidar and the rear ToFs do not
give; the rear camera is for reversing / docking / teleop views.

Pose: camera_rear_link (-0.212, 0, 0.300) in base_link, rpy (0, 20 deg, pi) (x looking backwards, z up),
camera_rear_optical_frame below it in the REP-103 optical convention. It is 108 mm below the lidar scan plane (no
occlusion of /scan) and outside the rear ToF cones. CSI flex to a Jetson at the rear of the deck: ~0.15 m.
Sim model: gz `camera` 640 x 480 at 15 Hz, HFOV 112 deg (`camera_rear_hfov` 1.9548), a pinhole matched on the
lens's vertical field; the real fisheye-like lens reaches further sideways in the image corners (~128 deg H) and is
strongly distorted (calibrate with the fisheye / equidistant model). Image noise sigma 0.007.

## 8. Electronics: reserved space and mass

Parts (11 Dec decisions): NVIDIA Jetson Orin Nano Super devkit (103 x 90.5 x 35 mm with heatsink + fan, ~175 g,
7-25 W, 9-20 V straight from the LiPo; needs fan intake air, USB 3 to the D435i, CSI to the rear camera), Teensy 4.1
(61 x 18 mm, ~5 g; SPI to the three BMI088 < 15 cm, wires to the encoders and the drivers), 2 x Pololu Dual VNH5019
(66 x 51 mm shield, ~25 g, MOSFET, runs cool, 20 mm height assumed with terminals and standoffs), 3S LiPo
(2200-5000 mAh, 190-400 g, low and central).

Method (`free_space_study.py`): every CAD mesh, the moved camera, the 2D lidar body + spacer, the rear camera and the
IMU plate voxelised at 5 mm in base_link over width -0.120 / 0 / +0.108, lift 0 / 40 / 80 mm, steering 0 / 45 / 90 deg
(27 poses, so the telescopic stages, lift carriages and legs sweep their volume). Keep-outs: nothing above base z
0.400 (lidar plane 0.420), nothing behind x -0.205 (rear camera view), inside the chassis footprint (|x| <= 0.200,
|y| <= 0.210). Then the chosen boxes were re-checked with an exact triangle-box test, 3 mm clearance, 12 poses
(`electronics_study.py`): **all free**.

Finding: **inside the chassis there is no room for a board the size of the Jetson or a VNH5019**: the width
stages (`tel*`, 30-315 mm base z, the whole chassis length) and the rotation shafts fill it. Free inside: the
under-tray centre pocket (a 2200 mAh pack along y), a side pocket under the chassis floor (a 5000 mAh pack, y -98 mm)
and the IMU-plate level around x 0, y 0 (where the old under-tray IMU sat above the floor opening). Everything larger
goes on the top deck, below the lidar keep-out.

| Part | Pose (base_link centre, mm) | Size (mm) | Mass | Why there |
|---|---|---|---|---|
| 3S LiPo 2200 mAh (**recommended**) | (0, 0, -25), long axis along y | 34 x 105 x 24 | 0.19 kg | lowest and central: the under-tray pocket; 55 mm below IMU A (no magnetometer on the BMI088; leads heavy-gauge, short to a deck power board) |
| 3S LiPo 5000 mAh (alternative) | (0, -98, -28), along y | 48 x 155 x 38 | 0.40 kg | the only pocket that fits it: low, but 98 mm to one side (CoG -2.5 mm in y) |
| Jetson Orin Nano devkit | (-147, 0, 346) on the deck rear centre, 15 mm free over the fan intake | 103 x 90.5 x 35 | 0.175 kg | the only free deck area that big besides the far corners; CSI to the rear camera ~0.15 m, USB 3 to the D435i ~0.40 m along the deck, fan intake open (the A1M8 overhangs only 12 mm of its rear edge, 24 mm above it); 297 mm and a deck plate away from the IMU plate (heat) |
| Teensy 4.1 | (30, 0, 30) beside the IMU plate, long axis along y | 18 x 61 x 12 | 0.005 kg | SPI to A / B / C: 30-42 mm centre to centre (runs well under 15 cm); encoder and driver wires 0.3-0.4 m (logic level, fine) |
| VNH5019 left / right | (160, +-170, 338) on the deck front corners | 66 x 51 x 20 | 2 x 0.025 kg | farthest free spots from the IMUs (322 mm surface to surface; 374-401 mm centre to centre); one board per side, so each side's motor leads run straight down the outer chassis side to its two wheels, never across the IMU plate; below the lidar plane and behind the D435i |

Rules kept: IMUs near the CoG with the Teensy beside them; drivers and the Jetson (both heat sources) on the deck,
~0.3 m above and away from the IMU plate; motor leads along the outer sides; LiPo low and central.

Effect of the masses (`electronics:=true`; +0.42 kg with the 2200 pack, +0.63 kg with the 5000 pack):

| | Robot mass | CoG shift (x, y, z) lift 0 / lift 80 | IMU lever arms A / B / C, lift 0 | lift 80 |
|---|---|---|---|---|
| CAD robot (default) | 14.96 kg | - | 25 / 40 / 38 mm | 22 / 38 / 36 mm |
| + electronics, 2200 mAh | 15.38 kg | (-1.2, 0, +3.2) / (-1.2, 0, +4.5) mm | 28 / 42 / 40 mm | 17 / 36 / 33 mm |
| + electronics, 5000 mAh | 15.59 kg | (-1.2, -2.5, +2.0) / (-1.2, -2.5, +3.9) mm | 27 / 43 / 38 mm | 18 / 38 / 32 mm |

The IMU placement stays right: the CoG still moves between base z 58 and 13 mm over the lift range, and the plate at
+30 mm stays in the middle of it.

## Sim implementation

`masqiller_description` xacro (generated by `tools/gen.py`; patched by `tools/patch_gen.py` here, so a
regeneration keeps the options). **Default = v2.** `sensor_mount:=v1` with the other args at `auto` reproduces the
pre-study URDF exactly (diffed with and without `sim:=true`). Launches that do not pass the args
(`swerve_sim_env/spawn_masqiller.launch.py` passes only `sim` and `rigid_suspension`) can set them by environment:
`MASQILLER_SENSOR_MOUNT`, `MASQILLER_LIDAR`, `MASQILLER_IMU_CONFIG`, `MASQILLER_CAMERA_REAR`, `MASQILLER_ELECTRONICS`
(e.g. `MASQILLER_SENSOR_MOUNT=v1` for the old robot).

| Arg | Values | Effect |
|---|---|---|
| `sensor_mount` | `v2` (default) / `v1` | v2: obstacle ToF pitch -4 deg, grid +-0.1745 rad (20 deg); cliff ToFs at arm y = wheel y, yaw 0 / pi, pitch 60 deg, grid +-0.1309 rad (15 deg); `camera_link` at (0.215, 0, 0.386) pitched 30 deg, yoke + cradle visuals moved with it. Frame names unchanged. |
| `lidar` | `auto` (default: 2d with v2, l2 with v1) / `2d` / `l2` | 2d: no L2 mesh or sensor, `laser_link` at (lidar2d_x, 0, lidar2d_plane_z) = (-0.06, 0, 0.420), A1M8 box + spacer visuals, gpu_lidar `lidar_2d` 1 ray x `lidar2d_samples` 1450 at `lidar2d_rate` 5.5 Hz, 0.15-12 m, resolution 0.5 mm, gaussian sigma `lidar2d_noise` 0.02 m -> gz `scan` -> ROS `/scan` (LaserScan, frame laser_link). `lidar_link` stays as an unused frame. |
| `imu_config` | `auto` (default: triple with v2, single with v1) / `single` / `triple` / `triple_only` | triple: `imu_{a,b,c}_link` + gz IMUs `imu_{a,b,c}` at 200 Hz with BMI088 noise -> `/imu/{a,b,c}/data`, **and** the legacy `imu` sensor on `imu_link` -> `/imu/data` (100 Hz), so the EKF, leveller and guard keep working until the fusion node (`imu_fusion.py`, publishes `/imu/data_fused`) is wired in. triple_only drops the legacy sensor. |
| `camera_rear` | `auto` (default: true with v2) / `true` / `false` | `camera_rear_link` + `camera_rear_optical_frame`, gz camera `camera_rear` (`camera_rear_width` 640 x `camera_rear_height` 480, `camera_rear_hfov` 1.9548 rad, `camera_rear_rate` 15 Hz) -> `/camera_rear/image_raw` + `/camera_rear/camera_info`, header frame `camera_rear_optical_frame`. |
| `electronics` | `false` (default) / `true` | adds the boxes of section 8 as fixed links with mass, box inertia and a visual (`elec_jetson_link`, `elec_teensy41_link`, `elec_vnh5019_{left,right}_link`, `elec_lipo_2200_link` or `elec_lipo_5000_link`); `battery:=small` (default, 2200 mAh, 0.19 kg, centre) / `large` (5000 mAh, 0.40 kg, side pocket). Off by default so the default robot mass stays the CAD 14.96 kg. |

Frame note: the rear image header is `camera_rear_optical_frame` (z forward, x right), like the D435i's
`camera_optical_frame`; `camera_rear_link` is the body frame (x backwards out of the lens). Use the optical frame for
projection; TF has both.

`config/gz_bridge.yaml` gained `/scan`, `/imu/{a,b,c}/data`, `/camera_rear/image_raw` and `/camera_rear/camera_info`
entries (idle when the sensors are absent).
1450 samples were kept (not 720): a single-ray gpu_lidar is far cheaper than the L2's 32 x 360 it replaces
(RTF in the check run below). gz cannot make the noise range-proportional: 0.02 m = 1 % at 2 m (too high near the
robot, too low beyond 2 m); a relay node would be needed for 1 % / 2 % / 2.5 % of range.
`tof_to_cloud.py` (masqiller_navigation) still assumes +-0.2356 rad for its 5 rays; with cone-min output all five
ranges are equal, so only the projected height of the outer rays is slightly off with v2.

**What the v2 default changes for other sims** (anything spawned with the default xacro from now on):
- no `/lidar/points` (L2) any more; `/scan` comes straight from the gz A1M8 at 5.5 Hz in `laser_link`. A
  `pointcloud_to_laserscan` that also publishes `/scan` from the L2 cloud would now have no input (and must not be
  run as a second `/scan` publisher). Set `MASQILLER_SENSOR_MOUNT=v1` (or `MASQILLER_LIDAR=l2`) to keep the old setup.
- `camera_link` moved (0.215, 0, 0.386), pitched 30 deg: TF carries it; only hard-coded camera poses need updating.
- ToF obstacle / cliff frames and cone widths changed (frame names unchanged), see the table above.
- `/imu/data` is unchanged (legacy sensor kept); three more IMU topics at 200 Hz each.
- one more camera (640 x 480 at 15 Hz) rendered: see the RTF in the sim check.

Real robot (`masqiller_bringup`): `config/sensors/lidar_rplidar_a1.yaml` + `launch/sensors/lidar_rplidar_a1.launch.py`
(rplidar_ros `rplidar_node` or sllidar_ros2 `sllidar_node`, /dev/ttyUSB0 @ 115200, frame laser_link,
angle_compensate, scan_mode Standard; raises a clear error when no driver is installed). `sensors.launch.py` and
`bringup.launch.py`: `lidar:=rplidar_a1` (default) | `l2` | `none`; bringup maps it to the URDF (`lidar:=2d`
unless l2).

### Sim check (headless, masqiller_test world, robot at (0, 0) yaw 0, ROS_DOMAIN_ID 98)

One run of the **default** xacro (no args, no `MASQILLER_*` environment; D435i and rear camera included),
`swerve_sim_env` `spawn_masqiller.launch.py`, started through `~/swerve_metrics/masqiller_tests/sim_gate.sh` at
01:30:30 (after the 01:27 stampede), 15 s of sim time, `sim/logs/run_v2default.out`:

| Check | Expected | Result |
|---|---|---|
| `/scan` | laser_link, 1450 samples, 5.5 Hz, 0.15-12 m | laser_link, 1450 samples (0.248 deg), **5.50 Hz** (sim time), 0.15-12 m, no return < 0.5 m (no self-hits) |
| post A / post B | 1.55 m at +48.5 deg / 2.70 m at -21.3 deg | **1.551 / 2.699 m** |
| kerb 60 mm ahead, platform 250 mm behind | invisible (below the plane) | inf / inf (nothing else within 12 m in that world) |
| scan noise | sigma 0.02 m | 19.6 mm per beam |
| `/imu/{a,b,c}/data` | 200 Hz, own frames, BMI088 noise, gravity on chip z / z / x | **199.8 Hz** each, frames imu_{a,b,c}_link; accel sd 0.024 m/s^2, gyro sd 0.0034 rad/s (= datasheet density x sqrt(200)); gravity +9.81 on A z, B z, **C x** (chip x = body z); turn-on offsets visible (accel up to 0.28 m/s^2, gyro up to 0.041 rad/s = 2.3 deg/s) |
| `/imu/data` (legacy) | 100 Hz, imu_link | 99.9 Hz, imu_link (noise off: `sensor_noise` default) |
| `/camera_rear/image_raw` | 640 x 480, camera_rear_optical_frame | 640 x 480 rgb8, camera_rear_optical_frame; platform behind the robot and the horizon in view, no robot part (`fig_sim_cam_rear.png`; only the robot's shadow at the bottom edge) |
| D435i colour / depth | ground ahead, no robot part | kerb at 1.35 m across the full image, post A, no robot part (`fig_sim_cam_front.png`); depth on the centre column 1.007 m at the image centre (expected 0.506 / sin 30 deg = 1.01 m), 0.624 / 0.479 m at 75 / 95 % rows |
| ToF cliff x4 | ~0.206 m (floor, v2 cone) | 0.205-0.206 m |
| ToF obstacle x4 | ~2.0 m (floor at the lower cone edge) | 1.93-1.97 m (rear, front-right); front-left 1.114 m = post A (1.10 m from that pod) |
| RTF | - | **0.23** with 3 other sims running (machine loaded); cameras came out at 5.6 Hz (rear) and 10.5 / 9.6 Hz (D435i colour / depth) in sim time instead of 15 / 30 Hz because rendering was the bottleneck. Lidar, IMU and ToF rates were exact. Re-measure RTF and camera rates on an idle machine before using them as timing results |


## Appendix: Unitree L2 options (obsolete since 11 Dec, kept for reference)

Kept from the first round (L2 replaced on 11 Dec). Raster of the CAD meshes, upright L2 with the sim FoV (-6..+90
deg), raise above the CAD spot, tilt forward by k deg (`lidar_all.log`, `lidar_minraise.log`):

| Option | Lens height (lift 0) | Camera shadow | Self-hits | First ground hit ahead |
|---|---|---|---|---|
| CAD spot (raise 0) | 0.478 m | -18..+19 deg (37 deg) | 3.5 % | 4.59 m (30 deg off-axis; straight ahead blocked) |
| raised 62 mm (minimum to clear the cradle, upright) | 0.540 m | none | 0 | 5.19 m |
| tilted 5 deg, raised 76 mm | 0.554 m | none | 0 | 2.83 m |
| tilted 10 deg, raised 90 mm | 0.569 m | none | 0 | 1.94 m |
| tilted 15 deg, raised 106 mm | 0.585 m | none | 0 | 1.47 m |
| tilted 20 deg, raised 124 mm | 0.603 m | none | 0 | 1.18 m |
| inverted, raised 200 / 300 / 400 mm | 0.68 / 0.78 / 0.88 m | -18..+19 deg | 22 / 15 / 11 % | 0.65 / 0.50 / 0.43 m |
