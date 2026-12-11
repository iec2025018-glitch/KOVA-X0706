# Switch plan: `imu_accel_source` gz → kinematic (prepared, NOT applied)

Date: 11 Dec 2026. Prerequisite reading: `RESULTS.md` in this directory.
Status: offline audit only. No sim was started, and no source, launch default or live config was changed.
- The proposed changes are the patches in `proposed/`, embedded below. Both pass `patch -p1 --dry-run` against `~/ros2_ws/src`.
- Apply them only after the current sim campaign.

Reproduce every number below without a sim (about 3 min of CPU):
```bash
cd ~/swerve_metrics/masqiller_tests/imu_check
python3 -B switch_consumers.py      # -> results/switch_consumers.json + .txt
```
`switch_consumers.py` replays the recorded `results/imu_gz.npz` and `imu_kinematic.npz` (same course, same profile) through each consumer's own maths:
- `terrain_proprioception.Observer` is imported unchanged. The script sets `sys.dont_write_bytecode`, so nothing is written into `~/ros2_ws/src`.
- `imu_complementary`, the leveller accel tilt and the `slip_odometry` attitude/observer are re-implemented line for line.
- The `imu_complementary` replay reproduces the recorded live node to 0.01–0.02° (kinematic: 1.56° / 0.520° RMS, gz: 0.79° vs 0.77°).
- The 1 kHz `diagnose_steps.csv.gz` gives what the gz 100 Hz sampler shows at all 10 sampling phases.

Proxies, so read the numbers as consumer-side estimates rather than live measurements:
- The EKF / wheel twist is replaced by the GT body velocity (μ 1 lane, no slip).
- `/imu/data_fused` is replaced by the single BMI088 stream `/imu/a/data`, with the at-rest offset removed as calibration would remove it.
- Wheel-command ramps are taken as phase start + 0.8 s (0.5 s ramp at 0.6 m/s² + `cmd_steady_s` 0.3 s).

## 1. What changes for a consumer (from the recordings)

| Signal (100 Hz `/imu/data`, gravity removed with the message attitude) | gz (this run's phase) | kinematic | GT (anti-aliased) |
|---|---|---|---|
| Horizontal \|a\| raw peak, flat start / flat stop (m/s²) | 0.19 / 0.19 | 0.69 / 1.00 | 0.62 / 0.67 |
| … descent / stop after descent | 0.17 / 0.20 | 1.10 / 0.99 | 0.67–0.72 |
| … board edge (climb) / spins | **3.62 / 5.56** (impulse samples) | 0.70 / 1.75 | 0.64 / 0.95 |
| Same, spike-filtered + 0.05 s LP (`a_f`), stop | 0.18 | 0.68 | 0.67 |
| gz raw peak in the stop at each of the 10 sampling phases (1 kHz log) | **9.42** (47 samples > 1.0), 0.53, 0.20 × 8 | 1.02–1.13 at every phase | |
| \|f\| − g during the flat stop, max | 0.012 | 0.056 (= 0.006 g) | |
| Accel lag vs GT (5 Hz band, x axis) | 47.7 ms (aliasing artefact) | 8.4 ms | 0 |

The switch makes start/stop accelerations about 2.5× larger than gz showed in this run's phase. They then equal the truth. It also removes the 3–9 m/s² single-sample impulses that gz shows at the board edge, in spins and, at one of the 10 phases, in every ramp.

The kinematic stream still carries a real 50 Hz ripple: the wheel commands step every 20 ms, filtered by the 40 Hz BMI088 low-pass. Its raw 100 Hz peaks therefore reach 1.0–1.13 m/s² in ordinary 0.6 m/s² ramp stops.

## 2. Per-consumer table

Classes: **U** = unaffected. **I** = improves, no change needed. **R** = threshold retune. **A** = algorithm change. **D** = data or metric discontinuity only (code fine, old numbers not comparable).

| # | Consumer (file) | Accel signal / threshold it uses | gz → kinematic, what it sees (replay) | Class / action |
|---|---|---|---|---|
| 1 | `masqiller_recovery/scripts/terrain_proprioception.py`: **IMU impact gate** (B5/D3 hard-stop skid) | raw horizontal \|a\| (bias-corrected), max over `impact_window` 0.15 s, > max(a_lim = `a_body_max` 0.8 + uphill g, `impact_acc` **1.0**) | Ordinary ramp stops: gz 0 % impact (this phase; 100 % at the bad phase, 9.4 m/s²), kinematic 7.5 % of the stop and 4.8 % of the descent. Spins: 26 % → 1.6 %. | **U, keep 1.0, re-validate.** The ramp-stop "impacts" are harmless: the skid trigger also needs a wheel-command step (`skid_cmd_step`), and a ramp stop has none. Raising `impact_acc` to 1.3 would clear them, but a replay of the existing gz datasets with 1.3 adds false skid alarms on all 4 wheels (v330 `low_mu_centre`, v330s `split_mu`, 0.66 s, GT = stall). Gripping hard stops decelerate at about 1.0–1.3, so 1.0 is the right separator: μ ≤ 0.075 slides are ≤ 0.74, and motor braking is ≤ a_body_max. Comment-only fix in patch 1. |
| 2 | Same: **skid slide decay** | `a_f` (median spike filter `acc_spike` 3.0, `acc_tau` 0.05 s), clamped [`a_slide_min`/`a_slide_flat` 0.3, a_lim] | stop decel 0.18 → 0.68 (GT 0.67) | **I.** With gz the decay was pinned to the 0.3 floor (0.4× phase) or to a_lim (7.8× phase). Now it decays at the true rate, so SLIPPING duration will match GT better. `acc_spike` 3.0 stays: kinematic max is 1.75, and it is for real contact spikes on the robot. |
| 3 | Same: **velocity observer** (k_track 3, k_bias 0.3, decouple_gate 0.07, `cmd_steady_s` 0.3) | integrated specific force minus gravity (msg attitude) | Innovation without the cmd_steady masking: gz 0.11–0.19 m/s (decouples 13 % of the start), kinematic 0.01–0.02 (GT attitude). With `/imu/data_filtered` attitude: gz 0.22, kinematic 0.06–0.09. Board edge with masking: gz 0.109 (> gate), kinematic 0.018. | **I.** Keep `cmd_steady_s` 0.3: with the filtered attitude the innovation (0.09) is still above the 0.07 gate. That residual is the complementary filter's tilt error leaking gravity, which #5 removes. Shortening `cmd_steady_s` can be revisited after #5 + switch (optional, not proposed). |
| 4 | `terrain_proprioception` roll/pitch, `masqiller_description/scripts/stability_guard.py`, `motor_model.py` gravity FF, `elevation_mapper.py`, `reconfig_policy.py`, `mission_bt.py`, `terrain_costmap` (orientation path) | **orientation only** (`/imu/data` = GT, or `/imu/data_filtered` / `/imu/attitude_fused` via `attitude_source` / `imu_filter`) | GT attitude: identical. Filtered attitude: inherits #5 (0.77° → 1.56° max without patch 1). | **U** directly. Indirect via #5, fixed by patch 1. Guard: stop margin 5°, a 1.5° phantom tilt in stops eats 30 % of it. |
| 5 | `swerve_sim_env/scripts/roboterrain/imu_complementary.py` → `/imu/data_filtered` (leveller and guard with `imu_filter` / `sensor_noise` on; `attitude_source:=filtered`) | gravity tilt from raw accel; gate \|\|f\| − g\| < 0.15 g; tau 1.0 s | Roll/pitch error while moving (max / RMS, °): gz 0.79 / 0.14, **kinematic 1.56 / 0.52** (stop 1.53, climb 1.47, descent 1.52). | **A (patch 1).** A magnitude gate cannot work: 0.65 m/s² braking changes \|f\| by 0.006 g (gates 0.02 g and 0.005 g leave the max at 1.56°). tau 2.0 → 0.98°, tau 3.0 → 0.80° (rest bias tracking slower). **Odometry-acceleration compensation** (as slip_odometry `att_comp`) → **0.34° / 0.083°**; with tau 1.5: 0.32°. A gate on \|a_odom\| > 0.1 gives 0.47°. With gz the compensation makes it *worse* (1.06°), so the launch couples `accel_comp` to `imu_accel_source == kinematic`. |
| 6 | `masqiller_description/scripts/corner_leveler.py` | default `tilt_source: orientation` (→ #4/#5). Opt-in `tilt_source: accel` / `auto` with `leveler_imu:=/imu/data_fused`: accel LP `accel_tau` 0.5 s | Orientation: via #5. During stops `/cmd_vel` = 0 means rest mode at **full gain** with a 0.5° deadband, so a 1.5° phantom pitch would drive the lifts; patch 1 → 0.34° (inside the deadband). Accel tilt, max error: stop 0.98 → **2.13°** (`/imu/data`), 1.46 → 2.21° (fused proxy). Climb/descent 5.1 → 5.4°: that is the 0.5 s LP lag at the board edge, present in both sources. | Orientation path: fixed by patch 1. **Accel-tilt path: A (not blocking, opt-in only).** Point `leveler_imu` at `/imu/attitude_fused` (slip_odometry's compensated filter: 0.24° max, #7) instead of raw accel tilt. No diff proposed: `lb_tilt_test.py roll_narrow_lb_fused` is its only user, and it is static. |
| 7 | `masqiller_localization/scripts/slip_odometry.py` (`/imu/data_fused`): attitude filter with `att_comp` and IMU velocity observer (`k_obs` 1.5, `innov_floor` 0.04) | accel − wheel-derived body accel (tilt), integrated a_b (observer) | Attitude max: gz 0.46° (stop 0.37) → kinematic 0.24°. Without `att_comp`: 0.58 → 1.07°, so `att_comp` is right. **Observer innovation**: gz 0.079–0.094 m/s in every start/stop and on the board, **above** `innov_floor` 0.04, so the wheel covariance was falsely inflated in the fused EKF. Kinematic: 0.012 (flat), 0.033–0.035 (board edge). | **I.** No change. Keep `innov_floor` 0.04; the margin on board edges is small (0.035), so watch it in the loc re-run. |
| 8 | `masqiller_description/scripts/imu_fusion.py` (3 × BMI088 vote, still detection) | per-axis vote, `acc_abs_gate` 0.45 + 6σ; still: \|\|a\| − g\| < `still_acc` 0.25 | All 3 units get the same plugin treatment (gz: all sample the same physics step), so they agree either way. \|f\| − g in braking is 0.056 ≪ 0.25. | **U.** The offline selftest (regress `offline.imu_fusion.*`) does not touch Gazebo. |
| 9 | robot_localization `masqiller_navigation/config/ekf.yaml`, `masqiller_localization/config/ekf_fused.yaml` | `imu0_config` fuses **vyaw only** (ax ay az false), on `/imu/data` and `/imu/data_fused` | no accel input | **U** by the switch. Covariance is a separate item (§3). |
| 10 | `masqiller_perception/masqiller_perception/feel_logger.py` (E2 self-supervision) | RMS of mean-removed accel per window | Max over 1 s windows: start 0.15 → 0.35, stop 0.16 → 0.42, climb 0.54 → 0.48, descent 0.38 → 0.37 | **D.** Code fine. Any E2 records made with gz are not comparable; nothing consumes `acc_rms` yet (grep). Re-record. |
| 11 | `swerve_sim_env/scripts/roboterrain/rt_metrics_collector.py` (Suite B `rough_accel_mps2` 15, smoothness sum) | raw \|a\| incl. g | Max \|a\| moving 11.28 → 10.34; none > 15 on this course; mean unchanged (9.807 / 9.802) | **D** on rough worlds: fewer aliasing spikes, so fewer "rough" flags. Only matters if Suite B roughness numbers are compared across the switch. |
| 12 | `swerve_sim_env/scripts/roboterrain/teensy_emulator.py` (`timing:=realistic`) | content delayed by `imu.filter_delay` 3 ms (models the BMI088 filter) | Kinematic accel already lags 8.4 ms (box average + 40 Hz Butterworth), so it becomes about 11 ms in timing mode | **U** (≤ 5 Hz consumers: < 0.1 rad phase). Note: the plugin and the emulator now both model the filter for accel. The real robot reads accel at about 145 Hz BW (`masqiller_system.cpp`), group delay about 2 ms. Optional later: `imu_accel_cutoff` per sensor. |
| 13 | `masqiller_calibration` (`calib_imu.py`, `imu.py` bench / body static poses) | static means | rest is identical across sources (RESULTS.md) | **U.** |
| 14 | `~/swerve_metrics/sysid/sim/gz_susp_grip.py` S2 drop tests | `/imu/a/data` az after a 30 mm drop → `suspension/fit_suspension.py` | gz impact/bounce samples alias (1-step DART). Kinematic averages and 80 Hz-filters, as the real chip would. | **D**, re-run the S2 gz cross-check. |
| 15 | `masqiller_tests/loc` (analyze.py attitude table, replay.py bags with `/imu/data_fused`) | filtered/fused attitude errors, slip_odometry | #5/#7 change. Recorded bags are gz-era. | **D**, re-run (list §5). |
| 16 | Regress baselines (`regress/baselines.yaml`) | `offline.slip.*` replays recorded gz datasets; `vc.rate.imu.*` (rates); `vc.ekf.*` (gyro + wheels); `vc.wrench` (pose fit) | No baseline thresholds an IMU accel value directly. | **U** for existing checks. A re-recorded kinematic slip dataset adds a new `offline.slip.<tag>.*` block: `--accept --new-only` with a note. |
| 17 | `imu_check` criteria | `/imu/data_filtered` moving RMS ≤ 1.0°, max ≤ 2.5° | kinematic 0.52 / 1.56 today, 0.08 / 0.34 expected with patch 1 | **U**; becomes a regression guard for #5. |
| 18 | Real robot (`masqiller_hardware/src/masqiller_system.cpp`, `imu_fusion`) | real BMI088 | — | **U**. Enable `accel_comp:=true` for `imu_complementary` on the robot (real accel is true). |

The grep covered every `linear_acceleration` / `/imu/*` user in `~/ros2_ws/src`, `masqiller_tests`, `research`, `sysid` and `fastsim`. With no accel use, these were checked and are U: `timing_relay.py` (gyro only), `sensor_delay.py` (pass-through), `research/reconfig_bt`, `research/timing_model`, `lb_drive_test`. `fastsim` has no IMU-accel model.

## 3. `/imu/data` covariances

**Finding to correct first.** The "all-zero covariances" in RESULTS.md come from a `sensor_noise:=off` run, where the gz IMU has no noise model.
- `libgz-sensors-imu.so.10` references `GaussianNoiseModel::StdDev`, and gz-msgs IMU has `Float_V` covariance fields. So with `sensor_noise:=datasheet` the bridge very likely already carries stddev² (gyro 5.97e-6; accel 2.16e-4 with the BMI055 numbers in `sensor_noise.yaml`).
- **Verify with one echo in the first re-validation sim:** `ros2 topic echo --once /imu/data --field angular_velocity_covariance`, with and without `sensor_noise:=datasheet`.
- The default noise-off runs are zero for certain. robot_localization then clamps the 0 variance to 1e-9.

**Datasheet values.** Source: Bosch BMI088, BST-BMI088-DS001 rev 1.3, Table 4 (accel), Table 5 (gyro), Table 8 and register 0x10.
- Gyro: rate noise density 0.014 °/s/√Hz (0.1 °/s rms at BW 47 Hz). ODR 100 Hz with filter BW 32 Hz (`gyro_bw` 0x07) or 12 Hz (0x05). Zero-rate offset ±1 °/s.
- Accel: noise density **160 µg/√Hz (x, y), 190 µg/√Hz (z)**, ±3 g, normal mode. ODR 100 Hz gives a 40 Hz 3 dB cut-off. Zero-g offset 20 mg.
- Note: 175 µg/√Hz is used in `gen.py`, `imu_fusion.py` and `masqiller_system.cpp`; it appears on Bosch's product page, but not in rev 1.3 (the flyer says 230). This is a doc inconsistency (±9 %), not a blocker. `/imu/data` itself is modelled as a BMI055 (150 µg/√Hz) in `sensor_noise.yaml`, chip "assumed".

| /imu/data at 100 Hz | sim per-sample white noise σ = ND·√rate (the convention `masq_sensor_noise.py` uses for the gz `<noise>`) | band-limited chip value σ = ND·√BW (datasheet convention) |
|---|---|---|
| gyro (each axis) | 2.443e-4 × 10 = 2.44e-3 rad/s → **5.97e-6 (rad/s)²** | BW 32 Hz: 1.38e-3 → 1.91e-6 |
| accel x, y | 1.569e-3 × 10 = 0.0157 m/s² → **2.46e-4 (m/s²)²** | BW 40 Hz: 9.9e-3 → 9.8e-5 |
| accel z | 1.863e-3 × 10 = 0.0186 → **3.47e-4** | 0.0118 → 1.39e-4 |
| orientation | leave 0 (gz orientation is GT; nothing fuses it). It must **not** become −1: `corner_leveler` `auto` and `terrain_costmap` read −1 as "no orientation". | |

**Recommendation.** Use the per-sample column in the sim, because it matches the noise actually injected at `sensor_noise:=datasheet`. The robot (`masqiller_system.cpp`) already publishes 4.4e-6 / 6.7e-4 for its own ODR/BW, which is consistent.

**Where to set them.** Neither the gz bridge nor robot_localization can override IMU covariances, and the KinematicImu plugin cannot touch the message, because the gz Imu system publishes it. Patch 2 therefore adds `imu_cov_fill.py`:
- The bridge's `/imu/data` (or `/sim_true/imu/data` with the timing layer) is renamed `…_gz`, and the relay republishes the original name.
- It replaces only covariance blocks that are **all zero**. gz-filled blocks and −1 markers pass through.
- Launch arg `imu_covariance:=bmi088|off`, default `bmi088`.
- It is independent of the accel switch. It can land with it, because the EKF is re-validated anyway.

**EKF consequences.** Both EKFs fuse only vyaw from the IMU; accel is not fused, and `imu0` has no rejection threshold. A scalar steady-state check uses Q_vyaw 0.02/s, gyro 100 Hz and odom wz σ 0.05 at 50 Hz:

| R_gyro | gyro gain | odom gain | reported vyaw σ |
|---|---|---|---|
| 1e-9 (today's clamp) | 1.000 | 0.000 | 3e-5 rad/s (unrealistic) |
| **5.97e-6** (proposed) | 0.97 | 0.002 | 2.4e-3 rad/s |
| 1.91e-6 | 0.99 | 0.001 | 1.4e-3 rad/s |

- Behaviour barely changes: the gyro still dominates, as intended on a scrubbing swerve base. What changes is that the twist and yaw covariances become realistic, so consumers and Mahalanobis gates on the other sources (`ekf_fused` odom0/1/2 at 4–6 σ) see a sane prediction variance.
- The ekf.yaml needs no edit.
- Not fixed by any covariance: with `sensor_noise:=datasheet`, `/imu/data` has a turn-on gyro bias of σ 1 °/s, and no bias state exists in the 15-state EKF. The default EKF then follows the biased gyro. `/imu/data_fused` (imu_fusion learns the bias at rest) is the better `imu0` for noise runs. This is the existing `e_odom_fimu` variant in `loc/eval_stack.launch.py` and is unrelated to the switch.
  - **Correction (11 Dec, §7):** imu_fusion does *not* learn the bias in practice. Its stillness gates (|w| < 0.05 rad/s, ||a|−g| < 0.25 m/s²) are never met by the URDF's uncalibrated BMI088 offsets (unit b: ||a|−g| = 0.27), so `/imu/data_fused` keeps +0.004 rad/s. Patch 3 fixes both IMU paths.

## 4. Proposed diffs (not applied)

Apply order, after the campaign, then `colcon build --packages-select swerve_sim_env masqiller_recovery`:
```bash
cd ~/ros2_ws/src
patch -p1 --dry-run < ~/swerve_metrics/masqiller_tests/imu_check/proposed/01_kinematic_default.patch && \
patch -p1 < ~/swerve_metrics/masqiller_tests/imu_check/proposed/01_kinematic_default.patch
patch -p1 < ~/swerve_metrics/masqiller_tests/imu_check/proposed/02_imu_covariance.patch      # optional, independent
```
- Patch 1: the launch default becomes `kinematic`, and `imu_complementary.py` gets `accel_comp`, coupled in the launch to `imu_accel_source == kinematic`. The `terrain_proprioception.py` change is a comment only; there is no threshold change, see #1.
- Patch 2: covariance fill.
- Rollback: `imu_accel_source:=gz` restores the old accel, and `accel_comp` follows it automatically. `imu_covariance:=off` restores the old bridge topics.

### Patch 1: `proposed/01_kinematic_default.patch`

```diff
diff -ru a/masqiller_recovery/scripts/terrain_proprioception.py b/masqiller_recovery/scripts/terrain_proprioception.py
--- a/masqiller_recovery/scripts/terrain_proprioception.py
+++ b/masqiller_recovery/scripts/terrain_proprioception.py
@@ -377,8 +377,10 @@
         # slowest gripping wheel: k_i = rim_i / (EKF contact speed along the wheel), driven wheels not at full droop,
         # only while the motors drive (not brake). A rigid body cannot outrun a driven wheel that grips.
         # skid reference. The motors cannot brake the body faster than a_body_max (+ gravity on a slope) unless
-        # something else stops it, and then the IMU sees the hit (gz under-reads ramps with gripping wheels, but
-        # impulsive stops still show > impact_acc). Wheel odometry dropping faster than that while braking, with no
+        # something else stops it, and then the IMU sees the hit (> impact_acc). With a true-reading IMU (real BMI088,
+        # sim imu_accel_source:=kinematic) ordinary 0.6 m/s^2 ramp stops also peak at 1.00-1.13 m/s^2 raw (50 Hz
+        # command ripple): harmless, the skid trigger below also needs a command step (imu_check/SWITCH_PLAN.md).
+        # Wheel odometry dropping faster than that while braking, with no
         # impact, means the wheels locked and the body slides on: from then on the reference is the body speed
         # decayed by the IMU's measured deceleration (accurate while sliding: no wheel torque), clamped to
         # [a_slide_min, a_lim], until the wheels catch up, the IMU sees an impact or skid_max_s passes.
diff -ru a/swerve_sim_env/launch/spawn_masqiller.launch.py b/swerve_sim_env/launch/spawn_masqiller.launch.py
--- a/swerve_sim_env/launch/spawn_masqiller.launch.py
+++ b/swerve_sim_env/launch/spawn_masqiller.launch.py
@@ -259,7 +259,8 @@
 
 
 def add_kinematic_imu(urdf, source, cutoff='', debug_csv='', notes=None):
-    """imu_accel_source: gz (default, untouched) | kinematic | diagnose. kinematic adds the KinematicImu model
+    """imu_accel_source: kinematic (default since SWITCH_PLAN) | gz (old: one DART sample per output, aliases the 50 Hz
+    wheel-command impulses: 0.2x-7.8x the true acceleration by sampling phase) | diagnose. kinematic adds the KinematicImu model
     plugin (swerve_sim_env src/masqiller/kinematic_imu.cc): every gz IMU of the robot then takes its acceleration
     from d/dt of the sensor point's true velocity at the physics rate, low-passed to the BMI088 accelerometer
     bandwidth (normal mode: ODR 100 Hz -> 40 Hz, 200 Hz -> 80 Hz), instead of one per-step DART sample; gravity,
@@ -476,8 +477,11 @@
                                                                             or att_src == 'filtered'))
     att_topic = ATT_TOPICS[att_src] if att_src else ('/imu/data_filtered' if filt else '/imu/data')
     att_remap = [('/imu/data', att_topic)] if att_topic != '/imu/data' else []
+    # accel_comp: remove the wheel-odometry body acceleration before the gravity tilt. Only valid when the IMU reads
+    # the true acceleration (kinematic); with gz (0.4x) it over-compensates (imu_check/SWITCH_PLAN.md replay: 1.06 deg)
     imu_filt = [Node(package='swerve_sim_env', executable='imu_complementary.py', output='screen',
-                     parameters=[sim])] if filt else []
+                     parameters=[sim, {'accel_comp': arg('imu_accel_source').strip().lower() == 'kinematic'}])
+                ] if filt else []
     # leveler_profile (opt-in, default = unchanged): load_balance = load-space twist, lean to the polygon centre on gentle ground and share lift travel by tip margin on slopes (lean_mode margin),
     # traction mode, width hint (~/swerve_metrics/research/load_balancing); leveler_imu: the leveller's IMU topic
     # (e.g. /imu/data_fused: tilt then comes from the accelerometer, the fused message has no orientation)
@@ -599,10 +603,11 @@
                               description='A6 wheel-ground preset from config/masqiller_models/grip_presets.yaml (default = mu 1.0, no slip model)'),
         DeclareLaunchArgument('sensor_noise', default_value='off',
                               description='A8 sensor noise level: off | datasheet | x2 (config/masqiller_models/sensor_noise.yaml)'),
-        DeclareLaunchArgument('imu_accel_source', default_value='gz',
-                              description='IMU accelerometer source: gz (one DART sample per output, as before) | kinematic '
-                                          '(d/dt of the true sensor-point velocity every physics step, BMI088 low-pass; '
-                                          'KinematicImu plugin) | diagnose (plugin logs only)'),
+        DeclareLaunchArgument('imu_accel_source', default_value='kinematic',
+                              description='IMU accelerometer source: kinematic (default: d/dt of the true sensor-point velocity '
+                                          'every physics step, BMI088 low-pass; KinematicImu plugin, needs '
+                                          'GZ_SIM_SYSTEM_PLUGIN_PATH to include swerve_sim_env/lib) | gz (one DART sample per '
+                                          'output, the pre-switch behaviour: 0.2x-7.8x aliasing) | diagnose (plugin logs only)'),
         DeclareLaunchArgument('imu_accel_cutoff', default_value='',
                               description='with imu_accel_source:=kinematic: low-pass cutoff in Hz (empty = BMI088 table by ODR, < 0 = none)'),
         DeclareLaunchArgument('imu_accel_debug_csv', default_value='',
diff -ru a/swerve_sim_env/scripts/roboterrain/imu_complementary.py b/swerve_sim_env/scripts/roboterrain/imu_complementary.py
--- a/swerve_sim_env/scripts/roboterrain/imu_complementary.py
+++ b/swerve_sim_env/scripts/roboterrain/imu_complementary.py
@@ -11,6 +11,14 @@
 then tracked online by an integral term on the gravity error (Mahony-style, gain bias_ki).
 Params: alpha_tau (s, accel correction time constant, default 1.0), accel_gate (fraction of g, 0.15),
         calib_s (2.0), bias_ki (0.02), in_topic, out_topic.
+Linear-acceleration compensation (accel_comp, default false): the |a| gate cannot see horizontal braking
+(0.65 m/s^2 changes |f| by 0.02 m/s^2 = 0.002 g), so with a correctly reading accelerometer every start/stop leans
+the estimate by up to ~1.5 deg. With accel_comp the body acceleration from wheel odometry (odom_topic twist:
+d/dt low-passed accel_comp_tau + w x v, as slip_odometry.py att_comp) is subtracted before the gravity tilt; the
+correction is skipped while that acceleration exceeds accel_comp_max (wheel lock / skid: odometry is wrong).
+Only enable it when the accelerometer reads the true acceleration (real robot; sim imu_accel_source:=kinematic):
+offline replay (masqiller_tests/imu_check/SWITCH_PLAN.md) kinematic 1.56 -> 0.34 deg max while moving, but
+gz (0.4x under-read) 0.79 -> 1.06 deg. The published linear_acceleration is the raw one either way.
 """
 import math
 import rclpy
@@ -36,17 +44,44 @@
         self.ki = self.declare_parameter('bias_ki', 0.02).value
         tin = self.declare_parameter('in_topic', '/imu/data').value
         tout = self.declare_parameter('out_topic', '/imu/data_filtered').value
+        self.comp = bool(self.declare_parameter('accel_comp', False).value)
+        odom_topic = self.declare_parameter('odom_topic', '/odom').value
+        self.comp_tau = self.declare_parameter('accel_comp_tau', 0.08).value      # s, as slip_odometry.py
+        self.comp_max = self.declare_parameter('accel_comp_max', 1.5).value       # m/s^2
+        self.a_body = [0.0, 0.0]
+        self.t_ab = None
+        self.v_prev = None
         self.pub = self.create_publisher(Imu, tout, 20)
         self.create_subscription(Imu, tin, self.on_imu, 50)
+        if self.comp:
+            from nav_msgs.msg import Odometry
+            self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
         self.r = self.p = self.y = 0.0
         self.t = None
         self.t0 = None
         self.b = [0.0, 0.0, 0.0]
         self.acc = [0.0, 0.0, 0.0, 0]
 
+    def on_odom(self, m):
+        """body-frame acceleration of base_footprint from the wheel twist (imu_link is mounted rpy 0)"""
+        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
+        vx, vy, wz = m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z
+        if self.v_prev is not None and t > self.v_prev[2]:
+            dt = t - self.v_prev[2]
+            ax = (vx - self.v_prev[0]) / dt - wz * vy
+            ay = (vy - self.v_prev[1]) / dt + wz * vx
+            k = min(1.0, dt / self.comp_tau)
+            self.a_body = [self.a_body[0] + k * (ax - self.a_body[0]), self.a_body[1] + k * (ay - self.a_body[1])]
+            self.t_ab = t
+        self.v_prev = (vx, vy, t)
+
     def on_imu(self, m):
         t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
         ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
+        comp_ok = True
+        if self.comp and self.t_ab is not None and abs(t - self.t_ab) < 0.1:
+            ax, ay = ax - self.a_body[0], ay - self.a_body[1]
+            comp_ok = math.hypot(*self.a_body) <= self.comp_max
         ra, pa = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
         if self.t is None:                                   # initialise from gravity
             self.r, self.p, self.t, self.t0 = ra, pa, t, t
@@ -67,7 +102,7 @@
         self.r += dt * (gx + sr * tp * gy + cr * tp * gz)
         self.p += dt * (cr * gy - sr * gz)
         self.y += dt * ((sr * gy + cr * gz) / cp if abs(cp) > 1e-3 else 0.0)
-        if abs(math.sqrt(ax * ax + ay * ay + az * az) - G) < self.gate * G:
+        if comp_ok and abs(math.sqrt(ax * ax + ay * ay + az * az) - G) < self.gate * G:
             a = dt / (self.tau + dt)
             er, ep = ra - self.r, pa - self.p
             self.r += a * er
```

### Patch 2: `proposed/02_imu_covariance.patch` (applies on top of patch 1)

```diff
diff -ruN a/swerve_sim_env/cmake/roboterrain.cmake b/swerve_sim_env/cmake/roboterrain.cmake
--- a/swerve_sim_env/cmake/roboterrain.cmake
+++ b/swerve_sim_env/cmake/roboterrain.cmake
@@ -27,6 +27,7 @@
   scripts/roboterrain/mimic_follower.py
   scripts/roboterrain/lift_actuator.py
   scripts/roboterrain/imu_complementary.py
+  scripts/roboterrain/imu_cov_fill.py
   scripts/roboterrain/motor_model.py
   scripts/roboterrain/fault_injector.py
   scripts/roboterrain/stepper_model.py
diff -ruN a/swerve_sim_env/launch/spawn_masqiller.launch.py b/swerve_sim_env/launch/spawn_masqiller.launch.py
--- a/swerve_sim_env/launch/spawn_masqiller.launch.py
+++ b/swerve_sim_env/launch/spawn_masqiller.launch.py
@@ -362,6 +362,15 @@
                      'commands via teensy_emulator.py')
         # own file: ~/.ros/masqiller_sim/bridge.yaml is shared by every launch on this machine (other domains)
         bridge = OUT / f'bridge_timing_{os.getpid()}.yaml'
+    # imu_covariance (default bmi088): with sensor_noise:=off the gz IMU message carries all-zero covariances and
+    # robot_localization clamps them to 1e-9 (gyro over-trusted). The bridge then publishes <topic>_gz and
+    # imu_cov_fill.py republishes <topic> with BMI088 values in the blocks that are all zero (others untouched).
+    cov_topics = []
+    if arg('imu_covariance').strip().lower() not in ('', 'off', 'false'):
+        for b in bridge_src:
+            if b.get('ros_topic_name') in ('/imu/data', TRUE + '/imu/data'):
+                cov_topics.append(b['ros_topic_name'])
+                b['ros_topic_name'] += '_gz'
     bridge.write_text(yaml.safe_dump(bridge_src, sort_keys=False))
     if followers:
         cy = yaml.safe_load(ctrl.read_text())
@@ -382,6 +391,8 @@
                             '-x', arg('x'), '-y', arg('y'), '-z', arg('z'), '-Y', arg('yaw')])
     br = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
               parameters=[{'config_file': str(bridge)}, sim])
+    cov_fill = [Node(package='swerve_sim_env', executable='imu_cov_fill.py', output='screen',
+                     parameters=[sim, {'in_topic': t + '_gz', 'out_topic': t}]) for t in cov_topics]
 
     def spawner(name, ros_args=()):
         return Node(package='controller_manager', executable='spawner', output='screen',
@@ -514,7 +525,7 @@
     elif want('sensor_delay') and present and sd:
         extras.append(Node(package='swerve_sim_env', executable='sensor_delay.py', output='screen', parameters=[sim, sd]))
         msg += f"; sensor_delay.py: {len(sd['topics'])} topics -> *{sd['suffix']}"
-    return [LogInfo(msg=msg), rsp, spawn, br, jsb] + timing_nodes + tof_relay + extras + [
+    return [LogInfo(msg=msg), rsp, spawn, br, jsb] + cov_fill + timing_nodes + tof_relay + extras + [
             RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=others + [lift_act, driver, odom] + follower + imu_filt + leveler + guard + motor + stepper + faults))] \
         + safety_nodes(arg, sim, motor_on) + soil_nodes(arg, sim, js_true)
 
@@ -610,6 +621,9 @@
                                           'output, the pre-switch behaviour: 0.2x-7.8x aliasing) | diagnose (plugin logs only)'),
         DeclareLaunchArgument('imu_accel_cutoff', default_value='',
                               description='with imu_accel_source:=kinematic: low-pass cutoff in Hz (empty = BMI088 table by ODR, < 0 = none)'),
+        DeclareLaunchArgument('imu_covariance', default_value='bmi088',
+                              description='bmi088: imu_cov_fill.py fills the all-zero /imu/data covariances (BMI088 datasheet, '
+                                          '100 Hz) | off: bridge output as before'),
         DeclareLaunchArgument('imu_accel_debug_csv', default_value='',
                               description='with imu_accel_source:=kinematic|diagnose: per-physics-step log (dart / kinematic / output accel)'),
         DeclareLaunchArgument('tof_output', default_value='cone_min',
diff -ruN a/swerve_sim_env/scripts/roboterrain/imu_cov_fill.py b/swerve_sim_env/scripts/roboterrain/imu_cov_fill.py
--- a/swerve_sim_env/scripts/roboterrain/imu_cov_fill.py
+++ b/swerve_sim_env/scripts/roboterrain/imu_cov_fill.py
@@ -0,0 +1,51 @@
+#!/usr/bin/env python3
+"""Fill the covariances the gz IMU bridge leaves at zero (sensor_noise:=off has no noise model to take them from).
+
+in_topic (bridge output, e.g. /imu/data_gz) -> out_topic (/imu/data), every field copied; a covariance block whose
+diagonal is all zero is replaced by the diagonal below. Non-zero blocks (gz noise model present) and -1 markers
+(no estimate) are passed through untouched, so orientation_covariance[0] semantics stay as they are.
+
+Defaults: Bosch BMI088 (BST-BMI088-DS001 rev 1.3, Tables 4/5), per-sample white noise at the 100 Hz output rate,
+sigma = noise density * sqrt(rate) (the convention masq_sensor_noise.py uses for the gz <noise> stddev):
+  gyro  0.014 deg/s/sqrt(Hz) -> 2.443e-4 rad/s/sqrt(Hz) x 10 = 2.44e-3 rad/s  -> 5.97e-6 (rad/s)^2
+  accel 160 ug/sqrt(Hz) x/y, 190 z -> 0.0157 / 0.0186 m/s^2         -> 2.46e-4, 2.46e-4, 3.47e-4 (m/s^2)^2
+  orientation: left at 0 (gz orientation is ground truth; nothing fuses it)
+"""
+import rclpy
+from rclpy.node import Node
+from rclpy.qos import qos_profile_sensor_data
+from sensor_msgs.msg import Imu
+
+
+class CovFill(Node):
+    def __init__(self):
+        super().__init__('imu_cov_fill')
+        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
+        self.gyro = list(P('gyro_var', [5.97e-6, 5.97e-6, 5.97e-6]))
+        self.acc = list(P('accel_var', [2.46e-4, 2.46e-4, 3.47e-4]))
+        self.ori = list(P('orientation_var', [0.0, 0.0, 0.0]))
+        self.pub = self.create_publisher(Imu, P('out_topic', '/imu/data'), qos_profile_sensor_data)
+        self.create_subscription(Imu, P('in_topic', '/imu/data_gz'), self.on_imu, qos_profile_sensor_data)
+
+    @staticmethod
+    def fill(cov, diag):
+        if cov[0] < 0 or any(cov[i] != 0.0 for i in (0, 4, 8)) or not any(diag):
+            return cov
+        c = [0.0] * 9
+        c[0], c[4], c[8] = diag
+        return c
+
+    def on_imu(self, m):
+        m.angular_velocity_covariance = self.fill(m.angular_velocity_covariance, self.gyro)
+        m.linear_acceleration_covariance = self.fill(m.linear_acceleration_covariance, self.acc)
+        m.orientation_covariance = self.fill(m.orientation_covariance, self.ori)
+        self.pub.publish(m)
+
+
+def main():
+    rclpy.init()
+    rclpy.spin(CovFill())
+
+
+if __name__ == '__main__':
+    main()
```

Checked offline:
- Both patches apply (`--dry-run`), and every touched .py compiles.
- `slip/test_detector.py` passes 11/11 against the patched `terrain_proprioception.py`.
- `analyze.py` replays of `data/v330L`, `v06`, `v330s` and `v330` are unchanged by patch 1, because patch 1 has no detector parameter change.
- Rejected alternative: `impact_acc` 1.3 changes 2 of 39 scenarios, in the wrong direction (see #1).

## 5. Sim re-validation after the switch

All runs strictly one at a time through `sim_gate.sh`. The runners already export `GZ_SIM_SYSTEM_PLUGIN_PATH`. They are listed in priority order.

1. **imu_check, default path**
   - Run `./run_imu_check.sh kinematic`. Change its spawn line to drop the explicit `imu_accel_source` so the default is exercised, or simply confirm `IMU accel: kinematic` in `logs/spawn_kinematic.log`.
   - Expected: 14/14, with `/imu/data_filtered` moving max ≈ 0.3–0.4° and RMS ≈ 0.1° (patch 1).
   - Add one `sensor_noise:=datasheet` run and echo the covariances (§3).
2. **Slip / skid (B5/D3)**
   - Re-record a full dataset with `slip/harness.sh` + `slip_test.py` (all scenarios, `motor_model:=true`, the 330 rpm motor), tag e.g. `v330K`.
   - Then run `analyze.py --matrix 330 data/v330K.jsonl` and `regress/run_regress.sh offline` → `--accept --new-only --note "kinematic IMU"`.
   - Gates:
     - 0 false alarms;
     - stuck latency < 0.5 s;
     - hard-stop skids mu05_flat / spin / 3° slide still detected at about 0.18–0.21 s;
     - **log the raw `a_peak` on every hard stop**: gripping surfaces must exceed 1.0, low-μ slides must stay < 0.8. This is the actual check of the `impact_acc` 1.0 decision.
   - Then re-run the timing-model slip replay (`research/timing_model` harness) for the 0-false-alarm claim.
3. **Leveller + guard with the filtered attitude**
   - `verify_bullet.sh` `vb_lev_noise` (leveler, `sensor_noise:=datasheet`), `lev_drive.sh` (all cases), `lev2.sh` / `lev3.sh`.
   - `guard_runs.sh` and `stab101/queue_all.sh` (`d1`, `tilt`, `dyn` on/off).
   - Watch for lift motion during stops at rest (it should not appear with patch 1).
4. **Localisation**
   - `prio_all.sh` `loc` line (`harness.sh dev1`, `sensor_noise:=datasheet`), `loc/chain_ramp.sh`, `loc/chain_elev.sh`.
   - Then `analyze.py` attitude table: filtered/fused errors, and the fused-EKF drift. With `/odom_slip` innovation no longer inflating in starts/stops, the fused EKF should weight wheels more. Check that `innov_floor` 0.04 holds on edges.
   - Re-record bags for `loc/replay.py`.
5. **Regression suite**: `regress/run_regress.sh quick`, then `full`. Expected unchanged: `vc.*` rates, EKF drift and slope outcomes. Also compare `vc.rtf_mean` (plugin cost, expected negligible). `--accept` with a note.
6. **sysid**: `~/swerve_metrics/sysid/sim/run_all_gz.sh` S2 drop part + `postprocess_gz.sh` (suspension fit from `/imu/a/data`).
7. **Load balancing** (low priority): `research/load_balancing/sim/lb_tilt_test.py` case `roll_narrow_lb_fused` (accel tilt).
8. **Only if those numbers are compared across the switch**: Suite B roughness (`rt_metrics_collector`) and any E2 `feel_logger` sessions.

Not needed: calibration sims (static), the Nav2/SLAM groups (orientation only, unless they run `terrain_proprioception` with skid detection), reconfig/BT, safety and wind.

## 6. Risks

1. **Silent fallback to gz.** If a launcher does not put `~/ros2_ws/install/swerve_sim_env/lib` on `GZ_SIM_SYSTEM_PLUGIN_PATH`, the model plugin fails to load, and the IMU keeps the gz accel with no error on the ROS side. `sim.launch.py` and all masqiller_tests harnesses set it; other launchers were not audited. Check: the gz world log, or a stop-ratio spot check (imu_check `ANALYZE_ONLY`).
2. **Patch 1 must land together with the default switch.** Without `accel_comp`, `/imu/data_filtered` gets 2× worse (1.56° max). In stops the leveller is in rest mode at full gain with a 0.5° deadband, so it would move the lifts on a phantom pitch, and the guard loses up to 1.5° of its 5° margin. Conversely, `accel_comp` with gz accel is worse than none (1.06°); the launch coupling prevents that.
3. **`accel_comp` trusts wheel odometry.** On a wheel lock or skid the odometry acceleration is wrong. The `accel_comp_max` 1.5 m/s² gate skips the correction there; a long slide at < 1.5 m/s² still mis-tilts by up to atan(a/g) for its duration. The node was replayed offline with GT-derived acceleration only; `/odom` derivative noise is checked only in sim step 3.
4. **50 Hz ripple in the kinematic accel.** Raw peaks reach 1.0–1.13 in ordinary ramp stops, so the impact gate fires there. This is harmless today, because the skid trigger needs a command step. It would matter if someone later enables skid detection on ramp stops (the "ramp-rate skids" future work in slip/RESULTS.md), and then needs a filtered impact signal. The real robot has the same ripple if its command updates are 50 Hz steps.
5. **Results discontinuity.** Every gz-era number from an accel consumer is not comparable after the switch: slip datasets v330/v330s/v330L/v06, loc attitude, feel logs, Suite B roughness, sysid drop fits. Baselines need an explicit `--accept` with a note, not a silent rewrite.
6. **RL.** The switch should land before RL training starts (RL comes after the 6 priority groups), so no policy or observation normaliser learns the 0.2×–7.8× gz accel.
7. **Timing layer double count.** Accel lag is about 11 ms in `timing:=realistic`, against about 2–6 ms on the robot. This is negligible for current consumers.
8. **Covariance relay (patch 2).** It adds one Python hop at 100 Hz (sub-ms, plus CPU). Anything that subscribes the gz topic name directly sees `/imu/data_gz`; only `/imu/data` is renamed. The gz-fills-covariance-with-noise behaviour is inferred from library symbols and has not been observed yet.
9. **Limited climb data.** The 330 rpm motor stalls on the 10° board, so slope and board-edge evidence comes from about 0.2 m of climb and the descent. `innov_floor` (0.035 vs 0.04) and the leveller board-edge numbers should be re-checked on the Rubicon slopes in step 3.

Sources for §3:
- [Bosch BMI088 datasheet BST-BMI088-DS001 rev 1.3 (SparkFun mirror)](https://cdn.sparkfun.com/assets/c/c/e/4/7/BMI088_Datasheet.pdf)
- [Bosch BMI088 product page](https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi088/)
- [BMI088 product flyer](https://www.bosch-sensortec.com/media/boschsensortec/downloads/product_flyer/bst-bmi088-fl000.pdf)

## 7. Patch 3: gyro bias (`proposed/03_gyro_bias.patch`, prepared 11 Dec, NOT applied)

**Problem (loc dev1, 05:51, `sensor_noise:=datasheet`).** Every EKF's yaw error grows linearly; the fit residual is only 0.06°, so the error is a pure constant gyro bias.
- Default EKF (`imu0` = raw `/imu/data`): −0.01146 rad/s. That is the drawn z turn-on bias (−0.0116), entirely uncorrected. Result: 0.99 m/10 m and 20.6°/10 m.
- Every variant on `/imu/data_fused`: +0.0040 rad/s. Result: 0.33 m/10 m and 7.1°/10 m.
- Wheel odometry alone: 0.046 m/10 m and 0.86°/10 m.

**Root causes.**
1. robot_localization's 15-state EKF has no gyro-bias state. Whatever bias reaches `imu0` is integrated.
2. imu_fusion's stillness test uses absolute gates sized for calibrated parts: 0.05 rad/s on |w| and 0.25 m/s² on ||a|−g|.
   - The URDF offsets are within the BMI088 datasheet (±1 °/s, ±20 mg typ), but unit b has ||a|−g| = 0.27 m/s².
   - So the test never passes and no bias is ever learnt.
   - Replaying the dev1 motion through the unchanged `TripleImu` gives **+0.00402 rad/s with 0 still samples**, against +0.00396–0.00399 measured.

**Design (what real robots do).**
1. **Turn-on gyro calibration at boot while the vehicle is kept still.** This is the cumulative mean of the first `boot_calib_s` = 3 s of still samples.
   - This is what PX4/ArduPilot and most IMU drivers do at power-up.
   - On masqiller it runs on the Jetson side in `imu_fusion.py`. The Teensy only streams raw samples, so it needs no firmware change.
2. **Online ZARU** (zero-angular-rate update) at every later stop: an EMA with `bias_tau_s` 5 s, to track thermal drift.
3. **Stationarity comes from the wheels**, not from the gyro magnitude. The test requires all of:
   - wheel odometry twist ≈ 0 (`still_twist_topic` `/odom`, |v| < 5 mm/s, |wz| < 0.01 rad/s);
   - a bias-invariant variance test (gyro/accel std over 0.5 s below 3σ, as in ZUPT/SHOE detectors);
   - loose magnitude gates before calibration (0.1 rad/s, 1.0 m/s²);
   - a tight gate after calibration (`still_gyro_cal` 0.01 rad/s). This prevents a smooth slow turn from being learnt as bias; the sim has no vibration to reveal such a turn.
4. **Until the boot calibration is done, the published gyro covariance is 1e-2**, so the EKF leans on the wheels.
5. **The default EKF gets the same treatment.** `imu_fusion.py` now takes 1–3 inputs. `localization.launch.py` adds `gyro_bias:=true` (default):
   - it starts `imu_bias`, which reads `/imu/data` and publishes `/imu/data_unbiased` (100 Hz, no TF);
   - it overrides `imu0` to `/imu/data_unbiased`;
   - `ekf.yaml` is untouched, and `gyro_bias:=false` restores the raw topic.
6. **Files:** `masqiller_description/scripts/imu_fusion.py` (the self-test still passes), `masqiller_localization/config/localization_sources.yaml` (`still_twist_topic: /odom`) and `masqiller_navigation/launch/localization.launch.py`.
   - The patch applies alone and on top of patches 1+2 (checked with `--dry-run` and a stacked apply on a copy).
   - Apply it with `patch -p1 < .../proposed/03_gyro_bias.patch`, then `colcon build --packages-select masqiller_description masqiller_localization masqiller_navigation`.

**Offline validation** (`gyro_bias/`, about 25 min of CPU, no sim):
- `replay2.py a|b` replays the dev1 GT motion (from 7.2 s, stack start, to the end; 4 s of rest before driving) through the current and the patched core. It uses the URDF offsets and noise for a/b/c, and the drawn `imu` offsets for the single IMU.
- `reint.py` dead-reckons the logged `/odom` body increments with a yaw built from GT plus a chosen residual bias and weight. `analyze.py` then gives the standard metrics.
- The method was checked first: re-integrating with the logged EKF yaw reproduces the EKF drift (0.985 → 0.985, 0.331 → 0.332). The synthetic biases −0.0116 and +0.00402 give 1.000 and 0.335.

| path | residual z bias (rad/s) | drift m/10 m | yaw °/10 m |
|---|---|---|---|
| default EKF now (raw `/imu/data`) | −0.0116 | 0.985 | 20.6 |
| fused-gyro EKFs now | +0.0040 | 0.33 | 7.1 |
| patched single (wheel-gated) | +0.00016 | **0.010** | 0.24 |
| patched triple (wheel-gated) | +0.00012 | **0.008** | 0.16 |
| patched, no wheel gate (IMU-only fallback) | +0.00009 / −0.00019 | ~0.01 | ~0.2 |
| unbiased gyro (floor) | 0 | 0.007 | 0.04 |

The first IMU-only version of the patch, without the tight post-calibration gate, learnt smooth turns as bias and gave +0.010 rad/s. That is why `still_gyro_cal` exists and why the launch sets the wheel gate.

**EKF weighting (`imu0` vs wheel `vyaw`).** The current EKFs weight the gyro at about 0.985: the measured slope is 0.985–0.99 × the gyro bias.
- With the bias removed, keep that. Shifting weight to the wheels makes asphalt worse:
  - weight 0.9 → 0.009 m/10 m;
  - weight 0.5 → 0.025 m/10 m;
  - wheels only → 0.046 m/10 m.
- Asphalt is also the wheels' best case; scrub, slip and spin are worse.
- Re-weighting only pays if the residual bias stays ≥ 0.001 rad/s: at 0.003 rad/s, weight 1 → 0.249, 0.5 → 0.144, 0.2 → 0.082 m/10 m. That is the failure mode ZARU removes.
- So **no `ekf.yaml` re-weighting**. Patch 2's realistic gyro covariance is consistent with this.
- Watch item: the robot must stop at least once every few minutes for ZARU. Without stops, BMI088 thermal drift of ~0.015 °/s/K returns as yaw drift.

**Re-validation after applying:** run the §5 step 4 loc runs and check:
- `/imu/consistency` and `/imu/bias_consistency` show `calibrated: true` within about 4 s of the stack start;
- every EKF's yaw-error slope is below 3e-4 rad/s;
- drift is below 0.05 m/10 m on asphalt.

`regress` `vc.ekf.*` baselines change: accept them with a note.

## 8. Patch 4: accelerometer offset calibration (`proposed/04_accel_offset.patch`, prepared 11 Dec, NOT applied)

**Problem (loc dev2, flat asphalt, `sensor_noise:=datasheet`).** `/imu/data` orientation is GT (< 0.03°), but:
- `/imu/data_filtered` (imu_complementary on the single `/imu/data`): pitch +2.93°, roll −4.98° mean error.
- `/imu/attitude_fused` (slip_odometry's filter on `/imu/data_fused`): pitch +1.3…1.8°, roll ≈ 0.

**Root causes (offline, `loc` dev2 bag; scripts in `imu_check/accel_offset/`: accbias.py, att_replay.py, health03.py, val04.py).**
1. `/imu/data_filtered`: the turn-on accel offset drawn per spawn (BMI055 ±70 mg taken as 1σ, mode `mean`):
   (−0.502, −0.847, −0.041) m/s². On level ground an offset is indistinguishable from tilt: atan gives roll −4.96°,
   pitch +2.93°, exactly the measured error. Mount (imu_link rpy 0), frame and sign are correct; gyro bias is removed
   by the start-up calibration. No patch 01–03 touches it (01 = dynamic accel compensation only).
2. `/imu/attitude_fused`, two parts:
   - accel offsets of the URDF units (masqiller_gazebo.xacro `<mean>`), fused (−0.157, −0.092) m/s² → +0.9° pitch, −0.5° roll;
   - unlearnt gyro x/y offsets (0.017, 0.033 rad/s; the §7 stillness test never passes) → +0.6° pitch, +0.4° roll.
     Roll cancels by coincidence.
   - Unit c is voted out permanently (FAULTY) by the current code: its body-y gyro offset (−0.016) differs from
     a/b (0.025, 0.041) by more than the 0.035 rad/s gate. The fused stream is mean(a, b): gyro (0.017, 0.033,
     0.004), accel (−0.157, −0.092, −0.134); recorded at rest (0.017, 0.033, 0.004) / (−0.15…−0.18, −0.09, −0.11…−0.14).
   - Mounts are applied exactly once (tf_static: a 0/0/0, b yaw 90°, c pitch −90° yaw −90°; the per-unit body offsets
     reproduce the fused values).

**Patch 4 (needs 01; with 03 for the fused path; checked: 01+02+03+04 apply cleanly on a copy, launch `--show-args` parses).**
- `imu_complementary.py`: `acc_bias` (3 values, m/s², imu_link frame; default 0 = unchanged), removed before the tilt.
- `masq_sensor_noise.py`: keeps the drawn turn-on offsets (`DRAWN`).
- `spawn_masqiller.launch.py`: `imu_accel_cal:=false|true` (default env `MASQ_IMU_ACCEL_CAL`, else false) passes the
  drawn accel offset + a residual (`imu_accel_cal_residual`, default 0.02 m/s² = 2 mg) to imu_complementary.
- `fused_localization.py`: with env `MASQ_IMU_ACCEL_CAL=true` in sim, imu_fusion gets `acc_bias` = the a/b/c URDF
  offsets + residual (env `MASQ_IMU_ACCEL_CAL_RESIDUAL`), the same parameter calib_imu.py → calibration_params.yaml
  fills on the real robot.
- Real robot: the single IMU needs a one-time offset calibration (level + 180° yaw turn on the spot, mean of the two
  readings; or the BMI055 fast offset compensation). Store it as `acc_bias`.

**Offline before/after on the dev2 recording (error vs GT after t = 20 s, mean / RMS).**

| topic | now | after |
|---|---|---|
| `/imu/data_filtered`, patch 4 (exact offset) | pitch +2.97 / 3.11°, roll −4.75 / 4.85° | pitch −0.02 / 0.19°, roll +0.07 / 0.36° |
| same, offset + 2 mg residual (3 draws) | | pitch −0.17…+0.02°, roll −0.04…0.00° |
| `/imu/attitude_fused`, patch 3 only | pitch +1.57 / 1.67°, roll −0.15 / 0.57° | pitch +0.68 / 0.71°, roll −0.40 / 0.44° |
| `/imu/attitude_fused`, patches 3 + 4 | | pitch −0.09 / 0.22°, roll −0.01 / 0.06° |

The replays of the unpatched filters reproduce the recorded topics to 0.01°.

**Why it should not wait for the end of the campaign.** With `sensor_noise` ≠ off and imu_filter `auto`, the
leveller and stability_guard read `/imu/data_filtered`. They then see a random phantom tilt of σ ≈ 4° per axis,
redrawn at every spawn (dev2: 5.8° total). That uses up most of the guard's 5° margin and drives the leveller in rest
mode. Patch 4 is opt-in (default off), so applying it changes no live default. Turning it on with
`MASQ_IMU_ACCEL_CAL=true` for the noise runs that use the guard or leveller is the user's call.
