# masqiller calibration

Eight tools measure the real rover. Their output replaces the nominal CAD numbers in the URDF, the ROS parameters and
`hardware.yaml`, so that sim-vs-real comparisons (RQ4) use the geometry the robot really has. Each tool:

* has a CLI in `scripts/`;
* saves its raw recordings in a session directory (`.npz` + `.json`), so solving can be repeated offline;
* writes one YAML result.

`calib_merge.py` (section 8) turns the results into the three files the stack consumes. Everything is opt-in. Without
a calibration file, the URDF/xacro output, the nodes and `hardware.yaml` stay exactly as they were.

| # | Tool | Measures | Consumed by |
|---|---|---|---|
| 1 | `calib_imu.py` | BMI088 a/b/c: gyro bias; accel bias + scale (6-position bench); mounting rotation of each unit vs the body | URDF `imu_{a,b,c}_link_joint`; `imu_fusion` `gyro_bias`, `acc_bias`, `acc_scale` |
| 1c | `calib_imu_level.py` | accelerometer offset of the attitude IMU (`/imu/data`, or `/imu/data_raw` on the BNO055) by turning the robot 180 deg on one spot | `imu_complementary` `acc_bias` (`/imu/data_filtered`) |
| 2 | `calib_camera_intrinsics.py` | K, D for the D435i colour camera (pinhole) and the 160 deg IMX219 (equidistant fisheye) | camera_info YAML (`camera_info_url`) |
| 3 | `calib_camera_extrinsics.py` | camera_link pose in base_link from a target at a measured pose; D435i depth floor plane (pitch, roll, height) | URDF `camera_link_joint`, `camera_rear_link_joint` |
| 4 | `calib_lidar.py` | laser_link roll/pitch/yaw, height, and the offset along a wall normal | URDF `laser_link_joint` |
| 5 | `calib_wheel_radius.py` | effective rolling radius (mean, and per wheel in push mode) | `swerve_driver`/`swerve_odometry` `wheel_radius(_radii)`; `hardware.yaml` wheel encoder scale; URDF wheel radius |
| 6 | `calib_width.py` | width-belt scale, offset, backlash | `hardware.yaml` width `scale` / `offset` |
| 7 | `calib_steer_zero.py` | zero offsets of the 4 NEMA17 steering axes | `hardware.yaml` steer `offsets` (or `swerve_driver` `steer_offsets`) |

Run every tool from a sourced workspace:

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
```

The tools are installed to `lib/masqiller_calibration`, so run them as `ros2 run masqiller_calibration calib_imu.py ...`.
`--session DIR` is the recording directory, and each tool makes it if needed. Use one directory per robot and date, for
example `~/calib/2026-12-20`. On the real robot, leave `--sim-time` off.

## Equipment

* A **digital inclinometer** (0.1 deg).
* A **tape measure** or steel rule.
* A **feeler gauge** (or calipers).
* **Two 20 mm rods**, about 400 mm long, with clamps (section 6).
* A **straight wall** at least 2 m long, plus a free 4 x 4 m floor area with walls in lidar range (sections 5 and 7).
* A **120 mm cube jig** for the IMU plate: a wooden or printed cube with the plate screwed flat to one face. All
  six faces must be square, within 0.2 deg.
* A **printed checkerboard**: 9 x 6 squares (8 x 5 inner corners), 50 mm squares, on a flat board. ChArUco also works:
  `--target charuco:<sx>x<sy>:<square>:<marker>:DICT_5X5_100`. Measure the printed square size with calipers and use
  the measured value.

## Order

1. IMU bench (plate off the robot) → 2. intrinsics (cameras off or on the robot) → mount everything →
4. lidar square + tilt (records the IMU robot data at the same time) → 3. camera extrinsics → 5. wheel radius →
7. steering zero → 6. width belt → 1c. attitude IMU offset (any time after the IMU board is mounted, robot warm) →
8. merge.

Do step 4 before 5 and 7: they read lidar scans through the calibrated lidar pose.

---

## 1. IMU (BMI088 a, b, c)

### 1a. Bench: 6-position accelerometer + gyro bias

The cube jig holds the IMU plate so that one plate axis is exactly up at a time: +z, −z, +x, −x, +y, −y. Each position
records 20 s with the jig still.

```bash
ros2 run masqiller_calibration calib_imu.py bench-run --session S/imu_bench --duration 20 \
    --imu-topics a=/imu/a/data,b=/imu/b/data,c=/imu/c/data
ros2 run masqiller_calibration calib_imu.py bench-solve --session S/imu_bench --out S/imu_bench.yaml
```

The tool asks you to turn the cube before each position. Put the cube on a level table (check with the inclinometer)
and do not touch it while it records.

How the solve works:

* A_k = (a(+k) − a(−k)) / 2g for each axis.
* The 3 x 3 matrix [A_x A_y A_z] contains the scale factors (row norms) and the chip misalignment on the plate.
* bias = the mean of (up + down) / 2.
* gyro bias = the mean over all six still positions.

Results per unit: `acc_bias` (m/s²), `acc_scale`, `gyro_bias` (rad/s), the chip-vs-jig misalignment, and the residual.
A residual above 0.02 m/s² means the cube was not square or moved during a recording.

### 1b. On the robot: mounting rotation of each unit

```bash
ros2 run masqiller_calibration calib_imu.py robot-run --session S --incl prompt --static 15 \
    --imu-topics a=/imu/a/data,b=/imu/b/data,c=/imu/c/data
ros2 run masqiller_calibration calib_imu.py robot-solve --session S --bench S/imu_bench.yaml --out S/imu.yaml
```

The robot runs a fixed sequence using its own corner lifts:

1. level;
2. nose down (front lifts +80 mm);
3. level;
4. nose up;
5. level;
6. roll right;
7. level;
8. roll left;
9. level;
10. a slow spin in place (0.3 rad/s);
11. level.

At every static state the tool asks for the chassis roll and pitch. Put the inclinometer on the chassis top plate,
both axes. The same recording is used by the lidar tilt calibration (section 4).

How the solve works:

* For each unit, a Wahba / SVD fit aligns gravity (from the inclinometer roll/pitch) with the measured accel
  directions.
* The same fit also aligns the body rotation between states with the integrated gyro rotation. The spin about the
  vertical gives the third direction, so all 3 rotation axes are observable (see the singular values in the output).
* Gyro bias in place is the mean during the static states.

Output per unit: joint `xyz` (nominal, not measured), `rpy`, `gyro_bias`, `lever_arm` relative to `imu_link`, and the
bench `acc_bias`/`acc_scale`.

### 1c. Attitude IMU accelerometer offset (two headings)

`imu_complementary.py` (swerve_sim_env) turns the IMU that publishes `/imu/data` into `/imu/data_filtered`, the
roll/pitch that the stability guard, the corner leveller and the terrain nodes use with `attitude_source:=filtered`.
It takes roll and pitch from the gravity direction. On level ground an accelerometer offset b looks the same as a tilt:
roll ≈ b_y/g, pitch ≈ −b_x/g. An uncalibrated BMI055 (±70 mg) shows several degrees of tilt that is not there. For
example, the sim draw (−0.502, −0.847, −0.041) m/s² gave roll −4.96 deg and pitch +2.93 deg on flat ground. This
tool measures b. The filter subtracts it through its `acc_bias` parameter. It is a different IMU from the BMI088
plate of 1a/1b.

**Which topic.** Calibrate the topic the filter reads. With `imu_driver:=bno055`, the driver's fused `/imu/data` holds
the BNO055 *linear acceleration* register (gravity removed), so the filter and this tool must use `/imu/data_raw`.
`bringup.launch.py imu_filter:=true` does this automatically. The tool rejects a topic that reads less than
about g at rest. With the ESP32 board, use `/imu/data`.

**Procedure**

1. Power the robot and wait about 15 min. The offset drifts with temperature, on the order of 1 mg/K for this class of
   MEMS accelerometer, so calibrate at operating temperature.
2. Choose a hard, flat floor patch. It does not need to be level, because the tilt cancels, but keep it under about
   2 deg (see the accuracy notes). Mark the four wheel contact points with tape.
3. Set the lifts and the width to the same values for both headings. Use `leveler:=false`, the default: the corner
   leveller must not move the chassis between the two headings.
4. Start the robot (`bringup.launch.py sim:=false`, sensors on, motors holding), then run:

```bash
ros2 run masqiller_calibration calib_imu_level.py run --session S/imu_level --topic /imu/data_raw \
    --lat 25.43 --alt 98            # BNO055; ESP32 IMU: --topic /imu/data
#   --turn manual (default): turn the robot by hand or teleop, press Enter
#   --turn drive: the tool turns in place with /cmd_vel (swerve_driver running) at --turn-rate 0.4 rad/s
#   --headings 4: 0 / 90 / 180 / 270 deg (least squares, gives a residual), --still 20 s per heading
```

5. The tool records the first heading, still, for 20 s after a 3 s settle. It then asks you to turn the robot about
   180 deg about the vertical, so that the wheels go back onto the marks (the robot swaps ends), and records again.
   The recording runs through the turn, so the turn angle is measured by the integrated gyro (checked against the
   message orientation when there is one). A heading that is not still is recorded again (`--retries 2`).
6. The tool writes `S/imu_level/imu_level.yaml`. Then run `calib_merge.py --imu-level S/imu_level/imu_level.yaml`
   (section 8).

Offline: `calib_imu_level.py solve --session S/imu_level`, or `--file rec.npz|rec.csv`, or
`--bag <rosbag2 dir> --topic /imu/data_raw`. A recorded bag of the procedure is enough. Without window marks, the
still segments are found automatically (`--min-still 8`) or given with `--windows t0:t1,t2:t3`.

**Checks (rejected = exit code 2, no file written):**

* Each heading must be still: accel std ≤ 0.06 m/s² per axis, gyro std ≤ 0.01 rad/s, mean rate ≤ 0.05 rad/s, and
  the accel drift (mean of the first third vs the last third) ≤ 0.03 m/s².
* With 2 headings, the turn must be 180 ± 30 deg. With more headings, they must be spread out (resultant ≤ 0.5).
* \|accel\| at rest must be about g. This catches gravity-removed topics and wrong units.
* If the gyro has gaps during the turn, the tool uses the orientation. If neither is available, it stops, unless
  you pass `--assume-headings 0,180`, which is recorded as a warning.

**Formula.** In the IMU frame (imu_link), the robot stands on a plane and turns about the plane normal. The mean
reading at heading k is m_k = b + g·R_z(ψ_k)ᵀ·u, where u is the up direction in the robot frame at heading 0.
The horizontal part, with w = g·u_xy, is m_k,xy = b_xy + R₂(−ψ_k)·w. That is linear in (b_x, b_y, w_x, w_y).

* Exactly 180 deg: b_xy = (m₀,xy + m₁,xy)/2. The ground tilt is |w|/g.
* Measured ψ: the 4 x 4 system is solved exactly. A 170 deg turn is not an error. With ±15 deg turns on 5 deg ground,
  the plain average would be off by up to 0.08 m/s²; the measured turn removes that.
* N > 2 headings: least squares over 2N equations. This is optional. With 2 headings there is no redundancy (the
  residual is 0 by construction). With 4 headings (0/90/180/270) the residual shows whether the chassis sat the same
  way at every heading (uneven floor, spot moved, heading error), and the noise averages down by √2. Use 4 when the
  floor is doubtful. Use 2 for routine checks.
* The z offset comes from the magnitude: b_z = mean_k(m_k,z − √(g_local² − |m_k,xy − b_xy|²)). This assumes the
  sensor z is roughly up (small tilt) and the z scale error is about 0: a 1 % scale error gives a b_z error of 0.1 m/s².
  It also assumes g_local is known: use `--lat/--alt` (WGS84), since 9.80665 is 0.017 m/s² too high at Prayagraj.
  b_z barely affects the filter: it scales the measured tilt by (1 + b_z/g).
* What b_xy contains: the chip offset plus g × (board tilt relative to the chassis turning axis). This is the
  effective offset that makes the filter report the attitude of the **chassis**. imu_link has rpy 0 in the URDF,
  so nothing else corrects the board tilt. If the board is re-mounted, calibrate again.

The result also reports the ground tilt and its downhill direction, the chassis roll/pitch at each heading after the
correction, and the phantom tilt that the uncalibrated filter shows. Quality numbers: noise and drift per heading, the
turn and its source, the gyro vs orientation difference, the residual, b_z per heading, |f| − g, and the white-noise
plus heading uncertainty of b_xy (`acc_bias_xy_sigma`, `tilt_accuracy_deg`).

**Accuracy.** On synthetic data (`test/offline/test_imu_level.py`: offsets ±0.7 m/s², ground 0.5–5 deg, turns
165–195 deg, noise 0.015 m/s², 20 s per heading), b_xy was within 1.3 mm/s² (0.007 deg) and b_z within 0.6 mm/s². On
the robot the limits are physical:

* **Floor and chassis seating.** 1 mm of unevenness under one wheel over about 0.3 m is about 0.2 deg of different
  tilt between the headings, and about half of that ends up in b. Use 4 headings and look at the residual.
* **Heading error.** The gyro scale error is 1–2 % of the 180 deg turn. The resulting error in b is |w|·ε/2:
  0.004 m/s² (0.03 deg) on 1 deg ground, and about 5 times that on 5 deg ground. Keep the spot near level.
* **Temperature.** The offset drifts on the order of 1 mg/K (0.06 deg/K).

Expect about 0.1–0.2 deg (1–3 mg). That is the residual the sim assumes (`imu_accel_cal_residual` 0.02 m/s²),
compared with several degrees uncalibrated.

**When to redo:**

* the IMU board is re-mounted or replaced;
* the BNO055's own offsets change (`set_offsets`, its own calibration), or the ESP32 IMU range/filter configuration
  changes;
* the ambient temperature differs from the calibration by more than about 10 K;
* after a hard impact;
* otherwise monthly. A 2-heading `run` is a 1-minute check: update the value when b changed by more than 0.02 m/s²
  (0.12 deg).

**Use it.** Run `calib_merge.py --imu-level ...` to write `imu_complementary: acc_bias` into
`calibration_params.yaml`, then use either of:

* `ros2 launch masqiller_bringup bringup.launch.py sim:=false imu_filter:=true calibration_params:=<file>`
  (starts `imu_complementary` on `/imu/data_raw` for the BNO055);
* `export MASQILLER_CALIBRATION_PARAMS=<file>` for a filter started any other way, for example `ros2 run`.

The filter logs where its `acc_bias` came from. The consumers read `/imu/data_filtered` only with
`attitude_source:=filtered` (or `MASQILLER_ATTITUDE_SOURCE=filtered`). The default `gt` reads `/imu/data`, which is the
BNO055's own on-chip orientation, and that orientation uses the chip's own offsets, not this value. Check the result
on a level spot: the `/imu/data_filtered` roll and pitch should match the inclinometer on the chassis top plate.

## 2. Camera intrinsics

```bash
ros2 run masqiller_calibration calib_camera_intrinsics.py capture --session S/intr --name front \
    --topic /camera/camera/color/image_raw --count 30
ros2 run masqiller_calibration calib_camera_intrinsics.py solve --session S/intr --name front --model pinhole
ros2 run masqiller_calibration calib_camera_intrinsics.py capture --session S/intr --name rear \
    --topic /camera_rear/image_raw --count 30
ros2 run masqiller_calibration calib_camera_intrinsics.py solve --session S/intr --name rear --model fisheye
```

Move the board slowly through the whole image: centre, the four corners, the edges, near and far, and tilted up to
about 40 deg in both directions. A frame is kept only when the board is found and its position, size and tilt differ
from every frame already kept, so holding still does not add data.

For the 160 deg lens, the corners of the image matter most. Bring the board close to the lens edges.

The solve:

* drops views worse than 3x the median error;
* gives 1-sigma values for fx, fy, cx, cy by leave-one-out;
* writes `<name>_camera_info.yaml`. Use it as the driver's `camera_info_url`. Also give it to the extrinsics with
  `--intrinsics`.

Accept the result when the reprojection rms is below 0.5 px and the fx sigma is below 0.5 %.

## 3. Camera → body extrinsics

Put the board vertically in front of the camera, 0.6–1.0 m away, and measure its pose in base_link with a tape.
`--target-center "x y z"` is the board centre (the middle of the inner corner grid) in base_link. base_link is the
midpoint between the four steering axes, 120 mm above the floor at lift 0; see SENSOR_MOUNTS.md M1/M2.
`--target-facing-yaw` is the direction the printed face looks: 180 means facing the robot from the front.
`--target-tilt` is the board's lean back from vertical.

The orientation of a board on a table is easier to get right than a 6-DoF pose. Use a square on the floor against the
wheel faces to set the yaw.

```bash
ros2 run masqiller_calibration calib_camera_extrinsics.py capture --session S --name front \
    --topic /camera/camera/color/image_raw --info-topic /camera/camera/color/camera_info \
    --depth-topic /camera/camera/depth/image_rect_raw --depth-info-topic /camera/camera/depth/camera_info --frames 10
ros2 run masqiller_calibration calib_camera_extrinsics.py solve --session S --name front --joint camera_link_joint \
    --target-center "0.95 0 0.32" --target-facing-yaw 180 --target-tilt 0 \
    --intrinsics S/intr/front_camera_info.yaml --ground --incl "0.0 0.1" --base-height 0.120
# rear camera, board behind the robot (facing yaw 0):
ros2 run masqiller_calibration calib_camera_extrinsics.py capture --session S --name rear --topic /camera_rear/image_raw \
    --info-topic /camera_rear/camera_info --frames 10
ros2 run masqiller_calibration calib_camera_extrinsics.py solve --session S --name rear --joint camera_rear_link_joint \
    --target-center "-0.85 0 0.30" --target-facing-yaw 0 --intrinsics S/intr/rear_camera_info.yaml
```

Notes:

* The PnP pose of the board is combined with its measured pose. The chessboard has a 180 deg ordering ambiguity; the
  solve picks whichever ordering lies closer to the nominal mount.
* `--ground` fits the floor plane in the D435i depth image (RANSAC). It reports:
  * the camera height above the floor;
  * the camera pitch and roll relative to the floor and to the chassis (using `--incl`, the chassis roll and pitch
    from the inclinometer).

  This independent pitch check needs no target.
* The accuracy depends mainly on the tape measurement: 1 cm of board-position error gives about 1 cm of camera
  position error and about 0.6 deg of rotation error at 1 m.

## 4. Lidar → body (RPLIDAR A1M8, laser_link_joint)

### 4a. Square against a wall (yaw, lateral offset)

Push the robot until both LEFT wheel faces touch a straight wall. Measure any gap with a feeler gauge.

```bash
ros2 run masqiller_calibration calib_lidar.py square-record --session S --duration 10
ros2 run masqiller_calibration calib_lidar.py square-solve --session S --wall left --gap 0.000
```

* The wall line (TLS fit in the scan) gives the lidar yaw.
* The known wall distance gives the lidar offset along the wall normal. The default distance is 0.253 m from base_link
  to the left wheel face at width 0; set it with `--wall-distance` if the width is not 0.
* `--second-wall front --second-distance D` (in a corner) also gives x.

### 4b. Tilt (roll, pitch, height, independent yaw)

The calib_imu robot-run (1b) already recorded the needed states. The corner lifts tilt the chassis by about 16 deg
(pitch) or 9.5 deg (roll), and the scan plane then cuts the floor:

```bash
ros2 run masqiller_calibration calib_lidar.py tilt-solve --session S --base-height 0.120
ros2 run masqiller_calibration calib_lidar.py spin-solve --session S        # lever-arm check only
ros2 run masqiller_calibration calib_lidar.py solve --session S --out S/lidar.yaml
```

The floor lines (direction and distance) of the four tilted states, together with the inclinometer roll and pitch,
fit four values by Levenberg-Marquardt: lidar roll, pitch, yaw, and the scan-plane height. `--base-height` is the
measured base_link height above the floor (M2), which turns the scan-plane height into a z in base_link.

`solve` combines the two methods:

* yaw and the wall-normal offset from the square;
* roll, pitch and z from the tilt;
* the rest nominal.

The spin check is weak: the lidar is only about 6 cm from the rotation centre.

## 5. Wheel radius

```bash
ros2 run masqiller_calibration calib_wheel_radius.py run --session S --distance 1.5 --speed 0.15
ros2 run masqiller_calibration calib_wheel_radius.py solve --session S --lidar S/lidar.yaml
#   or with a tape:  ... solve --session S --tape 1.503,1.498   (measured travel of the forward and return legs)
```

The robot sits still, drives 1.5 m forward, sits still, drives back, and sits still again. A wall must be within 4 m
in front or behind.

The solve:

* gets the body travel per leg by ICP of the averaged still scans, through the calibrated lidar pose;
* takes the wheel angle from `/joint_states` (827.2 counts per wheel revolution);
* computes the radius as travel divided by angle.

The result is the mean effective radius under load. For per-wheel radii, use `push`: disable the motor drivers and
push the robot along a wall by hand. Powered wheels all follow the same speed command, so their per-wheel numbers
mostly show slip.

Encoder check: `encoder_counts_per_rev_if_radius_nominal` is how many counts per wheel revolution the nominal 40 mm
radius would need. A value far from 827 points at a wrong gear ratio rather than a radius error.

## 6. Width belt (scale, offset, backlash)

Clamp a vertical rod (20 mm, about 400 mm long) to each arm module at x = −0.06 m (abeam the lidar), so it crosses
the scan plane at about y = ±0.30 m. Start with the robot in the open, with no wall within 0.75 m on the sides.

```bash
ros2 run masqiller_calibration calib_width.py run --session S/width --values=-0.09:0.09:0.03
ros2 run masqiller_calibration calib_width.py solve --session S/width --rod-separation-at-zero 0.600 \
    --hw-scale <current hardware.yaml width scale> --hw-offset <current offset>
```

* The sweep goes up through the values and then down again.
* At each step the lidar measures the separation of the two rods, from their circle centres.
* The fit is `separation = a + 2 s cmd − b dir`, which gives the belt scale `s` and the backlash `b` (arm travel).
* The offset needs an anchor: either the rod separation at true width 0 (measure it with calipers when the arms are
  at their mechanical zero), or `--anchor "cmd track_m"` (one tape-measured track).
* No rods? Use `--mode tape`: you type the measured track at every step.

The output includes the corrected `hardware.yaml` values: `scale_new = scale_old / s` and
`offset_new = s·offset_old + o`.

## 7. Steering zero offsets

```bash
ros2 run masqiller_calibration calib_steer_zero.py jig --module front_left     # repeat for each module (optional)
ros2 run masqiller_calibration calib_steer_zero.py run --session S
ros2 run masqiller_calibration calib_steer_zero.py solve --session S --lidar S/lidar.yaml --jig steer_zero_jig.yaml
```

`run` drives a fixed set of maneuvers in a 4 x 4 m area: forward, back, left crab, right crab, a spin each way, and
pivots about points 0.45 m to each side, ahead and behind. Each maneuver is followed by its reverse.

The solve:

* gets each maneuver's body twist from lidar scan matching;
* fits it to a rolling, no-side-slip model of the four modules.

Observability:

* Driving determines 3 of the 4 offset patterns: **common** (all four the same), **front–rear** and **left–right**.
* The **toe** pattern (FL − FR − RL + RR)/4 cannot be observed by driving, for any rotation centre: on the symmetric
  rectangle its lateral wheel forces cancel. It comes from the jig: hold a straightedge or square against each wheel
  and jog it flush; `jig` records it. Without the jig it is assumed 0 (`--toe-deg` sets it).

The convention is: true module angle = reported joint angle + offset. On the real robot the offsets go into
`hardware.yaml` steer `offsets` (the hardware plugin adds them). `--steer-in-driver` puts them into `swerve_driver`
and `swerve_odometry` instead, which is how the sim works.

## 8. Merge and use

```bash
ros2 run masqiller_calibration calib_merge.py --out-dir ~/calib/2026-12-20/out --imu S/imu.yaml --lidar S/lidar.yaml \
    --camera S/front_extrinsics.yaml --camera-rear S/rear_extrinsics.yaml --wheel S/wheel_radius.yaml \
    --width S/width/width.yaml --steer S/steer_zero.yaml --imu-level S/imu_level/imu_level.yaml \
    --hardware ~/ros2_ws/src/masqiller_bringup/config/hardware.yaml
```

`--imu-level` (section 1c) is checked before anything is written. It must be a `calib_imu_level.py` result with a
3-element `acc_bias`, measured in `imu_link` or in a frame left empty (CSV input). `--imu-level-any-frame` overrides
the frame check.

| File | Contents | How to use it |
|---|---|---|
| `masqiller_calibration.yaml` | `joints:` origin overrides (xyz, rpy) for the IMU, lidar, camera and steering joints; `wheel_radius` / `wheel_radii` | `export MASQILLER_CALIBRATION=<file>` before any launch (sim spawn and real bringup), or `xacro ... calibration:=<file>` |
| `calibration_params.yaml` | `imu_fusion`: `gyro_bias`, `acc_bias`, `acc_scale`; `imu_complementary`: `acc_bias` (`--imu-level`); `swerve_driver` / `swerve_odometry`: `wheel_radius` (+ `steer_offsets` with `--steer-in-driver`) | `ros2 launch masqiller_bringup bringup.launch.py sim:=false calibration_params:=<file>` (swerve_driver/odometry, + imu_complementary with `imu_filter:=true`); imu_fusion: `--ros-args --params-file <file>`; imu_complementary started any other way: `export MASQILLER_CALIBRATION_PARAMS=<file>` |
| `hardware_calibrated.yaml` | `hardware.yaml` with the wheel encoder scale, steer `offsets` and width `scale`/`offset` | `bringup.launch.py sim:=false hardware_params:=<file>` |

`MASQILLER_CALIBRATION` names the URDF override file. `MASQILLER_CALIBRATION_PARAMS` names the ROS-parameter file.
At the moment only `imu_complementary` reads the second variable, and only when its `acc_bias` parameter is zero and
`use_sim_time` is false, so a sim never picks up a robot file.

All overrides are opt-in. With `MASQILLER_CALIBRATION` unset and no `calibration:=`, the processed URDF is
byte-identical to the version without calibration support. This was checked for: default, sim, sim_v1,
sim_rigid_elec, sim_v1_mixed, real and real_mock.

## 9. Mapping to the SENSOR_MOUNTS.md measurements (M1–M13)

| M | Item | Calibration tool |
|---|---|---|
| M1 | steering-axis positions | tape (input); a wrong M1 shows up as a residual in the steering solve |
| M2 | base_link height | tape: `--base-height` for the lidar tilt and the camera ground |
| M3, M4 | lidar origin and tilt | tool 4 (yaw ±0.1 deg, roll/pitch ±0.1 deg, z ±2 mm, wall-normal offset ±2 mm) |
| M5, M6 | D435i position and pitch/roll | tool 3 (PnP + depth floor plane) |
| M7, M8 | IMU board / static check | tool 1 (mount rotation per unit, biases); attitude IMU (imu_link) offset: tool 1c |
| M9–M12 | ToF | not covered (tape and protractor, as listed in SENSOR_MOUNTS.md) |
| M13 | width travel | tool 6 (belt scale / offset / backlash) |

## 10. Validation in simulation

`test/sim/` holds the validation setup:

* `make_worlds.py` builds `worlds/calib_room.sdf`: an 8 x 8 m room, two target boards, and at x = 20 m the IMU cube
  jig and two jig cameras.
* `run_robot.sh` spawns the robot with a perturbed calibration file (`truth_width.yaml`) through `sim_gate.sh`, then
  runs `robot_session.py`. That script records every tool, calling the same CLIs that run on the real robot.
* `solve_and_validate.py` solves, merges and compares against the truth.

The sim supplies only the inputs a person measures on the real robot: the feeler-gauge gap, the board pose, the
inclinometer reading and the base height. It also relays the accel scale and the width-belt errors.

Perturbations:

* IMU b rotated 2 deg about (0.3, 0.5, 0.81), plus per-axis gyro and accel biases and accel scale 0.993–1.010;
* front camera pitch 33 deg instead of 30 deg;
* rear camera 22 deg pitch and 1 deg roll;
* lidar yaw 3 deg, roll 0.5 deg, pitch −1 deg, z +5 mm;
* wheel radius 0.041 m;
* steering offsets +1.5 / −1.0 / −0.5 / +2.0 deg;
* belt scale 1.05, offset 3 mm, backlash 4 mm.

```bash
cd ~/ros2_ws/src/masqiller_calibration/test/sim
bash run_robot.sh all truth_width.yaml ~/swerve_metrics/calibration/sessions/all
python3 solve_and_validate.py ~/swerve_metrics/calibration/sessions/all truth_width.yaml
python3 ../offline/test_solvers.py           # solver unit tests on synthetic data (no sim)
python3 ../offline/test_imu_level.py         # 1c: two/N-heading offset, rejections, CLI npz/csv/bag, calib_merge
python3 ../offline/test_imu_complementary_cal.py   # 1c: imu_complementary gets acc_bias from the file (needs rclpy)
```

Results: see `~/swerve_metrics/calibration/VALIDATION.md`.
