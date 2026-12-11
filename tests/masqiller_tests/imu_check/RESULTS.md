# IMU accelerometer-source check: gz vs kinematic (vs diagnose)

Date: 11 Dec 2026, roadmap stage A8 ("IMU aliasing fix"). Launch argument under test: `imu_accel_source:=gz|kinematic|diagnose` in `swerve_sim_env/launch/spawn_masqiller.launch.py`, which adds the `masqiller::KinematicImu` plugin (`swerve_sim_env/src/masqiller/kinematic_imu.cc`).

**Verdict:** `gz` fails 3 of 14 criteria, and so does `diagnose`, whose topics carry the gz value. `kinematic` passes all 14. **Recommendation: make `kinematic` the default** (details at the end). I did not change the launch default.

## How to re-run

```bash
cd ~/swerve_metrics/masqiller_tests/imu_check
./run_imu_check.sh                     # gz, kinematic, diagnose: 3 sims one after the other, then the analysis
./run_imu_check.sh kinematic           # a single source (the analysis then uses every results/imu_*.npz)
ANALYZE_ONLY=1 ./run_imu_check.sh      # analysis only, no sim
python3 imu_check_test.py selftest     # offline check of the analysis maths (synthetic exact and 0.4x data)
```

Every sim goes through `sim_gate.sh 5000`; the world is light, so the gate caps the request at 5000 MB. The sims run strictly one at a time with this isolation:
- ROS_DOMAIN_ID 96, GZ_PARTITION imu96;
- GZ_IP=127.0.0.1 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.

Cleanup kills only PIDs whose `/proc/<pid>/environ` carries both the domain and the partition. It never kills the runner or its ancestors. About 6 min per sim once the gate opens.

Outputs in `results/`:
- `imu_<source>.npz`: raw recordings, with the URDF and the phase times;
- `imu_check.json`: every metric;
- `table.md`, `analysis.txt`;
- `diagnose_steps.csv.gz`: the 1 kHz per-physics-step log of the diagnose run.

## Setup

- **World:** `validation_courses`, lane C1 `slope_10` (y = 5.0). Spawn at x = −2.0 on the flat floor; the 10° board starts at x = 1.0.
- **Robot:**
  - default spawn;
  - `motor_model:=true` (the yaml default is the user's JGB37-520 12 V 330 rpm motor, unchanged);
  - `sensor_noise:=off`, so the accel source is the only difference between runs;
  - `imu_filter:=true`, so `/imu/data_filtered` is evaluated;
  - `drop_sensors:=tof,d435i,lidar,camera`, which saves memory and does not touch the IMUs.
- **Profile (sim time):**
  1. settle 5 s
  2. **rest_flat** 15 s
  3. **drive_flat** vx 0.3 m/s for 4 s
  4. **stop_flat** 4 s (driver ramp 0.6 m/s²)
  5. **climb** vx 0.3 m/s until GT x ≥ 1.55, or until it stalls
  6. **hold_slope** 7 s
  7. **descend** vx −0.3 m/s until x ≤ −0.6
  8. stop 3 s
  9. **spin** +0.5 rad/s for 4 s
  10. stop 2 s
  11. **spin** −0.5 rad/s for 4 s
  12. rest 4 s
- **Climb stall:** the 330 rpm motor stalls on the 10° board after about 0.2 m. This matches its known ~4.2° hold limit (PROGRESS_LOG A5). The climb ends on stall detection (8.7 s). The robot is then fully on the board, including the board edge, and the hold is a true rest at GT pitch −12.2° (board plus suspension).
- **Ground truth:**
  - Source: the model pose (`base_footprint`) from gz-transport `/world/validation_courses/dynamic_pose/info` (~250 Hz in sim time). The IMU point and attitude come from the URDF fixed-joint chain: imu_link sits 0.0705 m above base_footprint, imu_a_link 0.15 m.
  - Specific force: f = R_imuᵀ(a + g).
  - The GT acceleration is the mean over each 10 ms grid cell, (v(t+5 ms) − v(t−5 ms)) / 10 ms, so it is itself free of aliasing.
  - Body rate comes from successive GT quaternions.
- **Comparison:** IMU and GT both go through the same zero-phase 5 Hz low-pass, 4th-order Butterworth, applied at the stream's own rate before resampling. The 60 Hz-class GT cannot resolve higher frequencies, and the consumers work below 5 Hz: leveller, stability guard, slip detector, complementary filter. The bug under test is a DC / low-frequency error, so it shows in full in this band.

## Pass criteria and why

| Criterion | Limit | Reason |
|---|---|---|
| At-rest accel std (raw 100 Hz, worst axis), flat and on the board | ≤ 0.05 m/s² | With noise off the sensor adds nothing, so any spread is a sim artefact. 0.05 is ~0.3° of tilt per sample and 2–3× the BMI055/088 datasheet white noise at 100 Hz. |
| \|f\| at rest vs g | ≤ 1 % | Keeps the complementary filter's 0.15 g accel gate and any accel-based tilt honest. |
| Gravity tilt (from the mean accel) vs GT attitude, flat and on the board | ≤ 0.3° | Noise off means no bias. 0.3° is well below the leveller resolution and the guard's 5° stop margin. |
| Flat stop: mean 5 Hz deceleration IMU / GT | 0.85–1.15 | Skid detection (B5/D3 hard-stop gate) and gravity feed-forward use accel magnitude. Historical bug: 0.38×–6.7×. |
| 5 Hz specific-force error RMS (vector): flat drive+stop, climb, descent | ≤ 0.15 m/s² | About 25 % of the 0.6 m/s² drive ramp, or ~0.9° of gravity-reference error for the attitude filter. |
| Gyro bias at rest | ≤ 0.002 rad/s | The EKF fuses vyaw only; 0.002 rad/s is 7°/min. |
| Gyro 5 Hz error RMS over all motion | ≤ 0.03 rad/s | Rate fidelity for the EKF. |
| Spin yaw-rate scale error | ≤ 1 % | A heading scale error goes straight into the EKF. |
| Gyro z lag vs GT (cross-correlation) | ≤ 20 ms | robot_localization fuses by stamp. |
| `/imu/data` orientation vs GT attitude (max) | ≤ 0.1° | Frame and convention check; `attitude_source:=gt` relies on it. |
| `/imu/data_filtered` roll/pitch error at rest | ≤ 0.5° | Leveller input. |
| `/imu/data_filtered` roll/pitch error while moving | RMS ≤ 1.0°, max ≤ 2.5° | Leveller and stability-guard input; the error must stay below half of the guard's 5° stop margin. |
| `/imu/data` rate | 97–103 Hz | EKF queue and filter dt. |

## Results (`/imu/data`, 100 Hz; runs at 06:22 to 06:45)

| Metric | Criterion | gz | kinematic | diagnose |
|---|---|---|---|---|
| /imu/data rate (Hz) | 97.0–103.0 | 100.0 ✓ | 100.0 ✓ | 100.0 ✓ |
| At-rest accel std, flat (m/s², worst axis) | ≤ 0.05 | 0.0000 ✓ | 0.0000 ✓ | 0.0000 ✓ |
| At-rest accel std, on the 10° board (m/s²) | ≤ 0.05 | 0.0007 ✓ | 0.0007 ✓ | 0.0017 ✓ |
| At-rest \|f\| error vs g, flat (%) | ≤ 1.0 | 0.00 ✓ | 0.00 ✓ | 0.00 ✓ |
| Gravity tilt error vs GT, flat (°) | ≤ 0.3 | 0.000 ✓ | 0.000 ✓ | 0.000 ✓ |
| Gravity tilt error vs GT, on the board (GT pitch −12.2°) (°) | ≤ 0.3 | 0.000 ✓ | 0.000 ✓ | 0.000 ✓ |
| **Flat stop: mean decel IMU / GT** | 0.85–1.15 | **0.39 FAIL** | **1.00 ✓** | **0.39 FAIL** |
| Flat stop: GT mean decel (m/s²) | | −0.657 | −0.649 | −0.658 |
| Flat stop: IMU mean decel (m/s²) | | −0.256 | −0.651 | −0.257 |
| Flat stop: peak GT / IMU (m/s²) | | −0.83 / −0.36 | −0.84 / −0.84 | −0.87 / −0.37 |
| Flat start: mean accel IMU / GT | | 0.37 | 1.00 | 0.36 |
| 5 Hz accel error RMS, flat drive+stop (m/s²) | ≤ 0.15 | 0.160 FAIL | 0.012 ✓ | 0.161 FAIL |
| 5 Hz accel error RMS, climb incl. board edge (m/s²) | ≤ 0.15 | 0.145 ✓ (marginal) | 0.013 ✓ | 0.139 ✓ |
| 5 Hz accel error RMS, descent incl. edge (m/s²) | ≤ 0.15 | 0.151 FAIL | 0.015 ✓ | 0.152 FAIL |
| 5 Hz accel error max, climb (m/s²) | | 0.487 | 0.062 | 0.507 |
| Gyro bias at rest (rad/s) | ≤ 0.002 | 0.00000 ✓ | 0.00000 ✓ | 0.00000 ✓ |
| Gyro 5 Hz error RMS, all motion (rad/s) | ≤ 0.03 | 0.0004 ✓ | 0.0017 ✓ | 0.0013 ✓ |
| Spin yaw-rate scale error (%) | ≤ 1.0 | 0.01 ✓ | 0.01 ✓ | 0.00 ✓ |
| Gyro z lag vs GT (ms) | ≤ 20 | 0.0 ✓ | 0.1 ✓ | 0.2 ✓ |
| /imu/data orientation vs GT, max (°) | ≤ 0.1 | 0.002 ✓ | 0.002 ✓ | 0.001 ✓ |
| /imu/data_filtered roll/pitch err at rest (°) | ≤ 0.5 | 0.045 ✓ | 0.009 ✓ | 0.008 ✓ |
| /imu/data_filtered roll/pitch err RMS moving (°) | ≤ 1.0 | 0.142 ✓ | 0.520 ✓ | 0.076 ✓ |
| /imu/data_filtered roll/pitch err max moving (°) | ≤ 2.5 | 0.77 ✓ | 1.56 ✓ | 0.34 ✓ |
| /imu/data_filtered yaw drift over run (°, info) | | 0.06 | −0.02 | 0.04 |
| **Criteria failed** | | **3** | **0** | **3** |

### Supporting diagnostics

- **Phase dependence of the gz value.**
  - Source: the 1 kHz `diagnose_steps.csv.gz`, sensor `imu`.
  - Method: the gz 100 Hz sampler was emulated at all 10 physics-step phases against the true 1-step derivative.
  - **gz:** the flat-stop decel ratio is **0.21–0.23× at 9 phases and 7.84× at 1 phase.**
  - **Kinematic output, same steps:** **0.999× at every phase.**
  - This is the documented phase-locked aliasing: wheel commands step every 20 ms, which makes 1-step acceleration impulses. Which phase a run lands on is deterministic per run (0.39× in both gz runs here, 0.38× and 6.7× in earlier logs). A single gz run can therefore look badly low or wildly high.
- **Rest is clean in every mode.** Per-step DART accel std at rest is 2e-9 m/s². Gravity direction and \|g\| are exact for all three sources, so the bug affects only *dynamic* acceleration, not static tilt.
- **BMI088 chain, `/imu/a/data`** (200 Hz, datasheet noise and turn-on offsets; offset removed using GT at rest):

  | | gz | kinematic | diagnose |
  |---|---|---|---|
  | Stop decel ratio | 0.63 | **1.00** | 0.58 |
  | Start accel ratio | 0.58 | **1.01** | 0.57 |
  | 5 Hz error RMS (m/s²) | 0.101 | **0.013** | 0.111 |

  The fix also covers the triple-IMU streams.
- **Gyro and orientation are unaffected by the source.** All three pass with large margins; the plugin only touches linear acceleration.
- **Filtered attitude:**
  - `/imu/data_filtered` is *worse* with kinematic: 0.52° RMS and 1.56° max while moving, against 0.14° / 0.77° for gz.
  - This is expected, not a regression. `imu_complementary.py` takes gravity from the accelerometer, with no linear-acceleration compensation. Its 0.15 g gate does not reject the 0.65 m/s² braking.
  - With the true acceleration, the stop leans the estimate by up to ~1.5°. That is what the real BMI088 will produce.
  - The gz source under-reads the acceleration (0.39×), so the filter looked better than the real robot can be.
  - It stays inside the criteria either way.
- **For the EKF (any source):**
  - `/imu/data` carries **all-zero covariances** (orientation, gyro and accel), because the gz bridge fills none.
  - robot_localization then over-trusts the yaw rate, since `imu0` fuses vyaw only.
  - This is unrelated to the accel source but worth fixing: set a gyro covariance in a relay or the bringup, e.g. (0.002 rad/s)² or the A8 datasheet value.

### Problems found while building the check, and the fixes in the check itself

| Problem | Fix |
|---|---|
| The ros_gz bridge `Pose_V -> tf2_msgs/TFMessage` drops the pose names (`child_frame_id` is empty), so the robot cannot be picked out of `dynamic_pose/info` on the ROS side. | The test subscribes to the Pose_V through gz-transport (Python `gz.transport`), the same way `stab101/dyn_test.py` does. |
| A first GT derived as the second difference of the irregular 1–8 ms pose stamps, then sampled on the 100 Hz grid, **aliased the same impulse train**: it read −0.42 instead of −0.9 m/s² in the stop. | GT acceleration is now the cell-mean Δv/Δt. |
| Resampling the 200 Hz BMI088 stream to 100 Hz by interpolation aliased its 50 Hz ripple to DC, making imu_a read 1.31× although its raw plateau mean matched GT. | Each stream is low-passed at its own rate first. |
| `<transmission>` / `<gazebo>` blocks also contain `<joint>` elements. | The URDF walker reads only top-level joints. The URDF is now stored in each npz. |
| The 330 rpm motor stalls on the 10° board, so the climb wasted time. | Stall detection ends the climb; the hold still happens on the board. |

`python3 imu_check_test.py selftest` passes after all fixes. It runs synthetic exact data (0 failures) and 0.4× decel data (only the decel-ratio criterion fails, as intended), including a lever arm and a 90°-rotated mount.

## Recommendation

**Make `imu_accel_source:=kinematic` the launch default.** I only recommend this; the launch default is unchanged.

1. **It is the only source that reports the true acceleration.**
   - Stop and start ratios are 1.00 against 0.37–0.39 for gz, and 0.999 at every sampling phase against 0.21–7.8 for gz.
   - The 5 Hz error falls about 10× (0.012–0.015 against 0.15–0.16 m/s²). This holds for `/imu/data` and for the BMI088 `/imu/a/data`.
2. **It changes nothing else.** Gravity, at-rest values, gyro, orientation, rate, frame and topics are identical to gz. Noise is still applied after it by the gz sensor.
3. **gz is unpredictable.** Its error depends on a per-run sampling phase, so any skid, slip, impact or gravity-feed-forward result tuned against it can be off by 0.2× to 8×.

**Before or with the switch:**
- Re-run the consumers that were tuned on gz accel:
  - the slip agent's IMU impact gate and B5/D3 hard-stop skid detection;
  - the stability guard and leveller with `imu_filter`.
- Their accel signals will be about 2.5× larger in stops and starts, which is the real value.
- Consider linear-acceleration compensation in `imu_complementary.py`, or a tighter accel gate. With the true acceleration its braking tilt error grows to ~1.5° max, which is still inside the 2.5° criterion.
- Separately, fill the `/imu/data` covariances for the EKF.

`diagnose` is a debugging mode only: its topics are the gz values, and it writes ~9 MB of gzipped per-step CSV per run. It is not a candidate default.
