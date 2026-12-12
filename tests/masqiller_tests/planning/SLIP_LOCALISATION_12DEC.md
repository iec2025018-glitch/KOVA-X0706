# Wheel-slip localisation on the RoboTerrain island (12 Dec)

Status: IN PROGRESS (notes written as the work goes; final summary at the end).

Problem (from RT_GATES_12DEC.md): island ideal Nav2 10/10 but GT errors 0.50 ... 20.2 m (~20 m drift during
blind pushes into the raised pad); island ideal_planner G2 3.9 m over-count during a ~100 s creep; maze OK (SLAM).

## 1. Which localisation chain the RoboTerrain runs use

- `planning/run_rt.sh` -> `harness.sh` (world + `spawn_masqiller.launch.py ... odom_tf:=false`) -> `nav_test.py`.
- nav_test.py starts `masqiller_navigation localization.launch.py sim:=true` with NO other argument, i.e.
  `localization_mode:=default`, `gyro_bias:=true`:
  - `swerve_odometry.py` (masqiller_description, started by the spawn launch): least-squares body twist from the 4
    modules (wheel speed x r along the measured steer angle) -> `/odom`. Twist covariance = twist_sigma^2
    ([0.02, 0.03, 0.05]) x (1 + (rms/0.01)^2), rms = fit residual of the 8 equations.
  - `imu_fusion.py` as `imu_bias` -> `/imu/data_unbiased` (single /imu/data with the turn-on gyro bias removed).
  - robot_localization EKF, `masqiller_navigation/config/ekf.yaml`, two_d_mode: odom0 = /odom vx, vy, vyaw;
    imu0 = /imu/data_unbiased vyaw. Nothing else: no exteroceptive input, no gate (no rejection threshold).
- MODE=rubicon (inspection, island): `slam:=false` + static TF map -> odom (identity). So the EKF output IS the
  pose Nav2 navigates in, and nothing ever corrects it. MODE=maze runs slam_toolbox (map -> odom correction),
  which is why the maze was mostly fine even though its EKF drifted 0.95 m.
- An opt-in alternative exists and is NOT used by the gates: `localization_mode:=fused` (package
  masqiller_localization: `slip_odometry.py` /odom_slip, `lidar_odometry.py` /lidar_odom (2D ICP, pose fused),
  `visual_odometry.py` /visual_odom (D435i RGB-D KLT + PnP, twist fused), `imu_fusion.py` triple IMU, config
  `ekf_fused.yaml`). Validated only in the walled loc arena (loc dev4/dev5/ramp5/ramp6: fused 5-6 mm end error).

Why slip passes straight through the default chain (analysis, before any run):
- The only translational velocity measurement is the wheel twist. The gyro constrains only yaw rate. With one
  velocity source, inflating its covariance only slows the EKF's convergence to it; it can't reject it.
- The covariance inflation in swerve_odometry.py only reacts to wheels DISAGREEING (fit residual). When all four
  wheels spin at the commanded speed while the body is held (pushing into a step, ideal velocity-controlled
  wheels), or all slip by the same ratio, the 8 equations are consistent: rms ~ 0, sigma stays 0.02 m/s, and the
  EKF integrates the full wheel speed.

(sections below are filled in as the runs finish)

## 2. Recording runs

Tools (new, planning/):
- `slip_trace.py` = nav_test.py unchanged + `slip_rec.py` (gz ground truth -> /sliptrace/gt, used by nobody else) +
  `slip_shadow.launch.py` (shadow slip / visual / lidar odometry + two shadow EKFs, never fed to Nav2) + a rosbag
  (mcap) of /joint_states (wheel speeds, steer angles), /cmd_vel chain, /odom, /odometry/filtered, IMU, shadow
  sources/EKFs, /scan. Run: `run_rt.sh <tag> slip_trace.py island` (domain 43 / plan3, through sim_gate).
- `slip_analyze.py <tag>`: per-window table (GT speed, wheel speeds, steer, cmd, odom sigma, fit rms, pitch, errors).
- `slip_replay.py <tag>`: offline robot_localization 2D EKF (loc/proposed/ekf05/ekf_offline.py) on the bag inputs.
  Validation: the replay reproduces the live EKFs of slip_ideal_g123_r1 exactly (default 6.601 m, sh_vis 0.546 m,
  sh_fused 12.113 m final error vs live 6.601 / 0.546 / 12.113).

### slip_ideal_g123_r1 (island ideal, goals 1-3 from the gate spawn; 09:31-09:50)
Reproduced: G1 SUCCEEDED (GT 0.24 m), G2 SUCCEEDED (GT 0.26 m), **G3 SUCCEEDED with GT 6.72 m off** (EKF error
6.60 m), robot pressed against the raised pad at GT (-7.09, -6.97), pitch 3.8 deg - the same spot as the gate's G3
(-7.09, -6.66).

Mechanism (4 s windows, t from the first EKF sample; slip_analyze.py):
| t s | GT v | /odom v | sigma_vx | fit rms | wheel r*w FL FR RL RR | steer deg | cmd vx vy | pitch | EKF err |
|---|---|---|---|---|---|---|---|---|---|
| 72 | 0.307 | 0.307 | 0.020 | 0.001 | 0.29 0.33 0.29 0.32 | 13 11 9 8 | -0.30 -0.06 | -1.0 | 0.08 |
| 76 | 0.078 | 0.176 | 0.156 | 0.071 | 0.10 0.07 0.25 0.29 | 15 13 10 9 | -0.26 -0.06 | +2.8 | 0.43 |
| 80-100 | 0.001 | 0.12-0.13 | 0.17-0.19 | 0.085-0.093 | 0.00 0.00 0.22-0.25 0.26-0.28 | 0-29 | -0.24 -0.01..-0.12 | +3.7..3.9 | 0.90 -> 3.35 |
| 104-140 | 0.001 | 0.05-0.13 | 0.09-0.18 | 0.04-0.09 | 0.00 0.00 0.11-0.25 0.02-0.27 | 11-47 | -0.10..-0.24 | +3.8..4.0 | 3.55 -> 6.60 |
- The robot reverses (cmd vx -0.24, MPPI without PathAngleCritic, camera facing away) into the 0.12 m pad face.
  The REAR wheels (leading) run against the step face and spin at the commanded 0.22-0.28 m/s; the FRONT wheels stop
  (velocity loop at its 1.5 N.m effort limit). The body does not move (GT 0.001 m/s) for 64 s.
- swerve_odometry's fit DID notice: rms 0.04-0.09 m/s, published sigma_vx inflated 4-9x (0.02 -> 0.09-0.19 m/s).
  **It made no difference**: the wheel twist is the EKF's only translational velocity input, so a larger variance
  only slows the filter's convergence to it; the EKF still integrates ~0.12 m/s (the least-squares mean of two
  stopped and two spinning wheels). EKF error 0.08 -> 6.60 m during the stall. Nav2 then declared G3 reached in the
  drifted frame (ekf_to_goal 0.12 m).
- Shadow estimators on the same episode (same bag):
  - sh_vis (slip odometry + D435i VO + gyro): **0.55 m** final error (vs 6.60). VO kept tracking the whole time:
    1475 of 1480 frames ok (texture-rich island ground; 467 tracked/inliers typical), VO speed 0.000 +- 0.008 m/s
    during the stall. Remaining drift 0.47 m: the 100 Hz wheel twist (sigma 0.18) still carries ~2 % of the
    velocity information against the 10 Hz VO (sigma 0.008), plus gate fights (19 VO / 18 wheel rejections).
  - sh_fused (+ 2D lidar odometry pose): **12.1 m**. LO had no usable returns on the open island (405 few_points,
    256 few_matches of 815 scans, scan plane 0.42 m) until the robot pitched 3.8 deg at the pad: the tilted plane then
    hits the ground ~6 m away, LO "matched" that against its stale spawn keyframe and published a pose near the spawn.
    The EKF's LO pose gate (5 sigma) let the 12 m jump through because P had grown during the 100 s LO outage.
    -> a second bug, in the opt-in fused mode: LO resumes after a long outage with a stale map/pose.
