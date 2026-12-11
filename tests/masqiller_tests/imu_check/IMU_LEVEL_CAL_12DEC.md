# Attitude IMU accelerometer offset: calibration tool and route to imu_complementary (12 Dec)

The gap: on the real robot, nothing measured the accelerometer offset of the IMU that feeds `imu_complementary.py`
(`/imu/data_filtered`), and nothing passed one to the filter. In sim, spawn_masqiller passes the drawn offset. On the
robot an uncalibrated offset shows up as several degrees of tilt that is not there (roll ≈ b_y/g, pitch ≈ −b_x/g),
and the stability guard and the corner leveller would act on it.

No Gazebo was used. Everything here is code plus offline tests, including a live test against a fake IMU publisher in
an isolated DDS domain (97, LOCALHOST) on private topic names.

## Findings while doing it

1. **Only the sim starts `imu_complementary`.** terrain.launch.py, field_dashboard, terrain_perception,
   terrain_proprioception and reconfig only *consume* `/imu/data_filtered` (with `attitude_source:=filtered`). They do
   not start the filter. So on the real robot the filter never ran. I added an opt-in start to
   `bringup.launch.py sim:=false imu_filter:=true`; the default is false, so nothing changes otherwise.
2. **The BNO055 driver's `/imu/data` has no gravity.** I checked the flynneva/bno055 source (`SensorService.py`).
   The fused `imu` message takes its linear_acceleration from buf[32:38], which is the LIA register (linear
   acceleration, gravity removed). `imu_raw` takes it from buf[0:6], the raw ACC register.
   - A complementary filter on the BNO055 `/imu/data` would see |a| ≈ 0. Its accel gate would never pass, so it would
     only integrate the gyro.
   - The filter and the calibration must therefore use **`/imu/data_raw`**. `imu_filter:=true` picks it
     automatically for `imu_driver:=bno055`.
   - The tool rejects a gravity-free topic.
   - BRINGUP_LADDER step 3 said "/imu/data accel z +9.81 at rest", which is wrong for the BNO055. I corrected it.
3. **`ros2 run masqiller_calibration <tool>` did not work for 8 of the 9 tools.**
   - CMake's `file(GLOB scripts/*.py)` had been evaluated when only calib_imu.py existed, so only that one was
     installed.
   - The scripts were also mode 644, and with `--symlink-install` the installed symlink is then not executable.
   - Fixed by `chmod +x scripts/calib_*.py` and one `--cmake-force-configure` build. All 9 are now in
     `install/masqiller_calibration/lib/masqiller_calibration/`.

## What was built

| File | What |
|---|---|
| `masqiller_calibration/masqiller_calibration/imu_level.py` (new) | Pure numpy maths: window stats and stillness checks, still-segment detection, gyro and orientation headings, the N-heading least squares, the z offset from the magnitude, the `calibrate()` pipeline, `local_gravity()` (WGS84) |
| `masqiller_calibration/scripts/calib_imu_level.py` (new) | CLI with `run`, `record` and `solve`. Live: continuous recording, still windows, and a turn by `manual` (Enter), `drive` (/cmd_vel spin) or `wait:SEC`. Offline input: session, `--file` npz/csv, or `--bag` (rosbag2, any storage). Writes `imu_level.yaml` via `results.write` |
| `masqiller_calibration/scripts/calib_merge.py` | `--imu-level FILE` writes `params['imu_complementary'] = {'ros__parameters': {'acc_bias': [...]}}`. It validates the tool and the 3 finite values, and refuses a frame other than imu_link or empty unless `--imu-level-any-frame` is given |
| `swerve_sim_env/scripts/roboterrain/imu_complementary.py` | `acc_bias` source order: (1) non-zero `acc_bias` parameter; (2) the `imu_complementary` block of `calibration_params_file`, a new parameter whose default `''` means env `MASQILLER_CALIBRATION_PARAMS` (the env is ignored with `use_sim_time`; `none` turns it off); (3) none. One `get_logger().info` line says which source was used; a missing file or block gives `.warning()` |
| `masqiller_bringup/launch/bringup.launch.py` | New `imu_filter` argument (default false) and `imu_filter_topic` argument (empty = `/imu/data_raw` for bno055, `/imu/data` for esp32). It starts `imu_complementary` with `calibration_params` |
| `masqiller_calibration/docs/CALIBRATION.md` | New section 1c (procedure, formula, checks, accuracy, when to redo, use). Also updated: the tool table, the order, section 8 (command, `--imu-level` validation, table row, the `MASQILLER_CALIBRATION_PARAMS` convention), M7/M8 mapping, the test commands |
| `masqiller_bringup/docs/BRINGUP_LADDER.md` | The `/imu/data` check row (BNO055 LIA), and a new 3.1 "Calibration files" with `MASQILLER_CALIBRATION`, `MASQILLER_CALIBRATION_PARAMS`, `calibration_params:=` and `imu_filter:=true` |
| `masqiller_calibration/masqiller_calibration/results.py` | Docstring only (imu_complementary in calibration_params) |
| `masqiller_calibration/test/offline/test_imu_level.py` (new) | 24 tests |
| `masqiller_calibration/test/offline/test_imu_complementary_cal.py` (new) | 13 tests (needs rclpy; nodes run with discovery OFF, a private domain, private topics, and the publisher replaced by a list) |

Backups are in `~/swerve_metrics/masqiller_tests/results/`:
- `masqiller_calibration_calib_merge.py.pre_imulevel`
- `masqiller_calibration_CALIBRATION.md.pre_imulevel`
- `masqiller_calibration_results.py.pre_imulevel`
- `swerve_sim_env_imu_complementary.py.pre_imulevel`
- `masqiller_bringup_bringup.launch.py.pre_imulevel`
- `masqiller_bringup_BRINGUP_LADDER.md.pre_imulevel`

Every existing file was replaced with temp + `chmod --reference` + `mv` in the same directory. The running sims
import the swerve_sim_env scripts through symlinks, so they only see the new file on their next start.

## Formula

Model, in the imu_link frame: the robot stands on a plane and turns about the plane normal.

    m_k = b + g · R_z(ψ_k)ᵀ · u

- m_k: mean reading at heading k
- u: the up direction in the robot frame at heading 0

The horizontal part, with w = g·u_xy:

    m_k,xy = b_xy + R₂(−ψ_k) · w

That is linear in (b_x, b_y, w_x, w_y).

- **Exactly 180 deg:** b_xy = (m₀,xy + m₁,xy)/2, and the ground tilt is asin(|w|/g).
- **Measured ψ** (integrated bias-corrected gyro, checked against the message orientation): solved exactly. A turn of
  170 deg is not an error.
- **N > 2 headings:** least squares. This is optional. With 2 headings the residual is 0 by construction (no check at
  all). With 0/90/180/270 the residual shows whether the chassis sat the same way at every heading (floor, spot,
  heading error), and the noise drops by √2.
- **z offset:** b_z = mean_k(m_k,z − √(g_local² − |m_k,xy − b_xy|²)). This assumes sensor z is roughly up, the z scale
  error is about 0 (1 % gives 0.1 m/s²), and g_local is known (`--lat/--alt`; 9.80665 is 0.017 m/s² high at
  Prayagraj). b_z only scales the filter tilt by (1 + b_z/g).
- **What b_xy contains:** the chip offset plus g × (board tilt relative to the chassis turning axis). This is the
  effective offset that makes the filter report the chassis attitude. imu_link has rpy 0, so nothing else corrects
  the board tilt. The test checks it: with a 1.2 deg board tilt, the filter attitude equals the chassis attitude
  within 0.002 deg.

The tool also reports:
- the ground tilt and its downhill direction;
- the chassis roll/pitch at each heading after the correction;
- the phantom tilt that the uncalibrated filter would show;
- noise and drift per window, the turn and its source, gyro vs orientation, the residual, b_z per heading, |f| − g;
- `acc_bias_xy_sigma` and `tilt_accuracy_deg` (white noise + a 2 deg heading sigma + drift).

Rejections exit with code 2 and write no file:
- not still: accel std 0.06, gyro std 0.01, mean rate 0.05, drift 0.03;
- with 2 headings, a turn outside 180 ± 30 deg; with more headings, headings bunched (resultant > 0.5);
- |a| far from g (gravity removed, or wrong units);
- fewer than 2 windows;
- a gap in the gyro with no orientation, unless `--assume-headings` is given (then a warning).

## Accuracy on synthetic data

- **2 headings, 25 cases** (b ±0.7 m/s², ground 0.5–5 deg, turns 165–195 deg, noise 0.015 m/s², 20 s per heading):
  max |b_xy err| 1.25 mm/s² (0.007 deg), max |b_z err| 0.56 mm/s².
- **Naive average without the measured turn:** up to 77 mm/s² (0.45 deg). Measuring the turn is what makes ±15 deg of
  turn harmless.
- **4 headings, 15 cases:** max 0.59 mm/s², residual ≤ 0.93 mm/s².
- **The sim's loc dev2 offset (−0.502, −0.847, −0.041):** the uncalibrated phantom tilt is −4.94/+2.93 deg (sim
  measured −4.96/+2.93). After calibration the chassis attitude error is 0.0014 deg.
- **Live, against a fake 100 Hz IMU** (b (0.31, −0.42, 0.12), 2 deg slope, `run --turn wait:12`): b recovered
  [+0.3103 −0.4219 +0.1200], ground 2.00 deg, turn −179.64 deg (= 180.36) from the gyro.
- **Live through `calib_merge --imu-level`, then `ros2 run swerve_sim_env imu_complementary.py` with
  `MASQILLER_CALIBRATION_PARAMS`:** `/imu_level_test/filtered` roll +1.21 / pitch −1.60 deg (truth +1.20/−1.60).
  Without the env: −1.23/−3.36 deg.
- **Expected on hardware: about 0.1–0.2 deg (1–3 mg).**
  - The limit is physical: floor flatness and chassis seating (1 mm under one wheel is about 0.1 deg), gyro scale
    error (|w|·ε/2: 0.03 deg on 1 deg ground), and temperature (about 1 mg/K).
  - This matches the sim's `imu_accel_cal_residual` of 0.02 m/s².

## Tests (real counts)

- `test/offline/test_imu_level.py`: 24 passed, 0 failed. Covers 2 and 4 headings, ground tilt and attitude, board
  tilt, 8 rejections (90 deg turn, no turn, rocking, still turning, drifting, BNO055 LIA, one window, bunched
  headings), gap with orientation fallback, assume-headings, auto window detection, local g, CLI on npz, csv and
  rosbag2 mcap, CLI rejection exit 2, `calib_merge --imu-level` writes the block, and `calib_merge` refuses a foreign
  frame.
- `test/offline/test_imu_complementary_cal.py`: 13 passed, 0 failed. Covers:
  - the file parser;
  - source order: none, env → file, the parameter wins, the env is ignored with sim time, `calibration_params_file`
    works with sim time, `none` turns it off, a missing block gives a warning;
  - a file value gives the same published bytes as the same value as a parameter;
  - the phantom tilt is removed;
  - **byte-identical published messages vs the pre-change node** in 3 configurations (no params; acc_bias as sim
    imu_accel_cal; acc_bias + accel_comp + use_sim_time with the env var set).
- Existing `test/offline/test_solvers.py`: 7 passed (ALL PASS), unchanged.
- `colcon test` has no registered tests in this package, so the files were run directly.
- The bringup `real()` was evaluated offline with a mock LaunchContext:
  - imu_filter false: 6 entities, no filter;
  - imu_filter true: the filter on `/imu/data_raw` (bno055) or `/imu/data` (esp32), or on `imu_filter_topic`;
  - `calibration_params` is attached as a ParameterFile.
- Build: `colcon build --symlink-install --packages-select masqiller_calibration` (plus one `--cmake-force-configure`).
  swerve_sim_env and masqiller_bringup are symlink-installed, so they were not rebuilt.

The only sim-visible change is one startup info line from imu_complementary, for example `acc_bias [...] from the
parameter`. The published data is byte-identical, as tested.

## Left for the user on hardware

1. Confirm the BNO055 driver version publishes LIA on `/imu/data` and raw ACC on `/imu/data_raw` (`ros2 topic echo
   /imu/data_raw --once`: z ≈ +9.8 at rest). For the ESP32 IMU, check that `/imu/data` contains gravity.
2. Calibrate:
   - warm the robot up for about 15 min; flat, hard spot; tape marks at the wheels; lifts and width the same at both
     headings; `leveler:=false`;
   - `ros2 run masqiller_calibration calib_imu_level.py run --session ~/calib/<date>/imu_level --topic /imu/data_raw
     --lat 25.43 --alt 98`;
   - turn the robot 180 deg back onto the marks and press Enter. Use `--headings 4` if the floor is doubtful.
3. `calib_merge.py --out-dir ... --imu-level ~/calib/<date>/imu_level/imu_level.yaml`, along with the other results.
4. Run `bringup.launch.py sim:=false imu_filter:=true calibration_params:=<out>/calibration_params.yaml`, or export
   `MASQILLER_CALIBRATION_PARAMS`.
   - The consumers use the filter only with `attitude_source:=filtered` (or `MASQILLER_ATTITUDE_SOURCE=filtered`).
   - The default `gt` uses the BNO055 on-chip orientation on `/imu/data`, which uses the chip's own offsets and not
     this value.
5. Check: on a level spot, the `/imu/data_filtered` roll/pitch should match the inclinometer on the chassis plate.
6. Redo after re-mounting the board or changing the BNO055 offsets or the ESP32 IMU config, after a change of about
   10 K in ambient temperature, after an impact, or monthly. Update when b moved by more than 0.02 m/s².
