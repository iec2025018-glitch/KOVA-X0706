# Wheel-slip localisation on the RoboTerrain island (12 Dec)

Status: COMPLETE 13:25 (summary in section 8).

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

### slip_ideal_g123_r1 (island ideal, goals 1-3 from the gate spawn; 09:31-09:40)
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
- Wheel efforts (joint_states) in the stall: front wheels -1.50 N.m (at the 1.5 N.m effort limit) with zero speed,
  rear wheels -0.6 N.m spinning against the step face. So it is NOT a uniform 4-wheel spin; the inconsistency was
  detected, and the estimator architecture (one velocity source) still could not use that.
- Wheel-vs-VO twist disagreement d = |v_wheel - v_VO| (wheel twist averaged over each VO interval), whole run,
  split by GT: normal driving (n 995) p50 0.001, p95 0.014, p99 0.042, max 0.099 m/s; slipping (wheel - GT > 0.05,
  n 478) p5 0.073, p50 0.124 m/s. -> a threshold ~0.05 m/s with 3-frame persistence separates them.

## 3. Fix

### 3a. Exteroceptive slip gate in slip_odometry.py (ref_gate, default off)
Established method: fault detection and exclusion of the wheel odometry with a redundant, independent velocity
sensor - visual odometry, as used for slip detection on planetary rovers (MER VO: Maimone, Cheng, Matthies 2007,
J. Field Robotics; Helmick et al. 2004 "Path following using visual odometry for a Mars rover in high-slip
environments"). Inflating covariance alone (what both odometry nodes did) cannot work when the wheels are the
only translational velocity source; the second source must be in the filter AND the inconsistent source must be
excluded, otherwise the 100 Hz wheel stream still outweighs a 10 Hz VO stream.
- `SlipOdomCore.on_gate_ref()`: reference twist (VO: body vx, vy between processed frames, covariance from PnP)
  compared with the mean wheel twist over the same interval (wheel history kept 2 s, so the VO lag is handled).
  d > max(ref_gate_abs 0.05, ref_gate_rel 0.20 |v_wheel|, ref_gate_k 3 sigma_ref) on ref_gate_n 3 consecutive
  references -> until ref_gate_hold_s 1.5 s after the last disagreeing reference stamp the wheel translational
  variance gets (10 d)^2 + 0.25 added (sigma >= 0.5 m/s): wheels excluded, the EKF follows VO + gyro.
  References less certain than ref_gate_sigma_max 0.05 m/s are ignored; no reference -> exactly the old behaviour.
  The VO value is never written into the wheel twist; only the trust decision uses it.
- Node: `ref_gate` (bool, default false), `ref_gate_topics` (default ['/visual_odom']); /odom_slip/info gets gate,
  gate_d, gate_events, gate_cmp. Selftest extended (agree -> no gate, wheels spin vs reference 0 -> sigma 3 m/s,
  release after the hold): PASS.
- Launch: `localization.launch.py ... localization_mode:=fused slip_gate:=true [slip_gate_refs:=visual]`
  (fused_localization.ekf_and_sources(slip_gate, slip_gate_refs)); nav_test.py env `LOC_ARGS` passes such args
  (unset = default EKF as before).

Offline check on slip_ideal_g123_r1 (SlipOdomCore re-run on the bag joint_states + IMU + VO; the gate-off replay
reproduces the recorded /odom_slip to |dvx| p99 1e-4 m/s; then the validated EKF replay):
| estimator | final error vs GT | note |
|---|---|---|
| default (live /odometry/filtered) | 6.60 m | wheel odom + gyro |
| sh_vis (slip + VO + gyro, = fused_sources:=slip,visual) | 0.55 m | live shadow = replay |
| gated slip + VO + gyro (slip_gate:=true) | **0.072 m** | gate active 53 s in 5 episodes, all with GT speed <= 0.003 m/s (no false trigger) |
| gated slip alone (no VO in the EKF) | 5.61 m | the gate is useless without the reference in the filter |

### 3b. lidar_odometry.py outage restart (reseed_gap_s, default 0 = off)
After reseed_gap_s without a registered scan the keyframe map is dropped and LO restarts from the latest
init_pose_topic (EKF) pose. Prevents the 12 m jump seen in sh_fused. Off by default (see the gates section for
whether it was enabled).

### slip_ip_g123_r1 (island ideal_planner, goals 1-3 from the gate spawn; 09:42-09:52)
G1 SUCCEEDED GT 0.52 m (EKF err 0.47), G2 SUCCEEDED GT 0.28 m, G3 SUCCEEDED GT 6.66 m (EKF err 6.59, pad push
again at (-7.10, -7.17), pitch 3.7 deg; same mechanism as above: rear wheels spinning against the pad face for
~55 s, front wheels at the 1.5 N.m limit). The gate's slow G2 creep was not reproduced this time, but the trace
shows the other trigger class directly:
- t 9.5-12.5 s, GT (-5.51, -1.76), flat ground 0.8 m from the spawn: the RIGHT wheels (FR, RR) stop at the 1.5 N.m
  effort limit while the LEFT wheels spin at 0.36 m/s; GT speed 0, and the body yaws -29 deg in ~1 s (roll 2 deg).
  /odom 0.14-0.19 m/s (fit rms 0.07-0.09, sigma 0.13-0.19 m/s, again inflated and again integrated): EKF error
  0.09 -> 0.48 m. Same class at t 32-44 s at (-2.92, -1.89): only RR turning (0.06-0.12 m/s), body still.
  The terrain there has no visible step in the goal survey; a contact artefact of the bullet trimesh collider
  (wheel snagging on internal mesh edges) is the likely physical trigger - a simulator issue, not fixed here. For
  localisation it is the same signature as the pad push: wheels turn, the body does not, VO sees it.
- This also explains the gate's G1 0.50 m (ideal) and is the likely mechanism of the ideal_planner G2 "creep"
  (repeated short stalls/snags while crabbing at 0.05 m/s): wheels counting motion the body does not make.

Offline on this bag (live shadows = replay to the mm):
| t s | default | sh_vis (slip+VO) | gated slip + VO |
|---|---|---|---|
| 20 (after the snag) | 0.476 | 0.051 | 0.016 |
| 90 (before the pad) | 0.283 | 0.089 | 0.073 |
| 150 (end) | 6.594 | 0.860 | **0.126** |
(LO again useless on the island: 482 few_points + 365 few_matches, 0 ok.)

## 4. Gates with the fix (live)
Config under test: `LOC_ARGS="localization_mode:=fused fused_sources:=slip,visual slip_gate:=true"` (fused EKF:
gated slip odometry + D435i VO twist + triple-IMU gyro; no lidar odometry, which has no returns on the island).
Everything else as the RT gates (same goal files, LAUNCH_EXTRA, NAV_ARGS, GOAL_TIMEOUT 200). Runner: run_rt.sh with
slip_trace.py SHADOW=0 (= nav_test.py + GT recorder + light bag; no shadow nodes).

### gate_rt_island_ideal_slipfix_g1 (island ideal + fix v1: ref_gate defaults abs 0.05 / n 3 / hold 1.5; 09:54-10:15)
`python3 slip_counts.py gate_rt_island_ideal_slipfix_g1`:
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | CANC (200 s) | ABOR 204 | ABOR 204 | ABOR 204 | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 |
| GT err m | 0.19 | 0.28 | 6.50 | 13.45 | 20.83 | 11.88 | 6.70 | 12.48 | 20.36 | 13.06 |
| EKF err m | 0.02 | 0.23 | 0.35 | 0.35 | 0.35 | 0.36 | 0.42 | 0.42 | 0.42 | 0.42 |
Nav2 2/10, GT <= 0.10: 0, <= 0.25: 1 (before: Nav2 10/10, GT 0 / 0, EKF error up to 20.4 m).
- Localisation fixed: the EKF error stayed <= 0.42 m for the whole 440 s run (before: 0.50 -> 20.4 m), and every
  Nav2 status is now honest (no SUCCEEDED with the robot metres away).
- The navigation failure underneath is now visible: G3 the robot again reversed blind into the raised pad (same
  spot) and could not get round it in 200 s; it was stalled most of the run (GT path 16.0 m vs 45.9 m of /odom wheel
  path; long episodes with one wheel spinning and three at the effort limit). G4-G6, G8-G10 = 204 GOAL_OUTSIDE_MAP
  (the next goal is > 10 m away in the 20 m rolling map once G3 failed: the leg cascade of RT_GATES open item 5).
  That is the perception/planning issue of RT_GATES open item 2 (front-only depth camera, MPPI reversing into unseen
  cells), not localisation.
- Residual 0.42 m: VO's own integrated pose over this run ended 0.016 m (max 0.042 m) from GT, and an EKF on VO
  twist + gyro alone 0.064 m. So the remaining error is wheel leakage into the fusion, not VO. Analysis next.

### Fix v2 (after gate v1): thresholds + wheel weight while VO is present
Offline (SlipOdomCore re-run + validated EKF replay) on three bags: slip_ideal_g123_r1 / slip_ip_g123_r1 /
gate_rt_island_ideal_slipfix_g1 (the last with the raw /imu/data gyro, the fused-IMU stream was not recorded; added
to the bag topics since):
| variant | final EKF err (m) | gate-on time (s) |
|---|---|---|
| VO twist + gyro only (no wheels at all) | 0.010 / 0.029 / 0.064 | - |
| v1 (abs 0.05, n 3, hold 1.5, wheel twist threshold 6 sigma as in ekf_fused.yaml) | 0.102 / 0.140 / 0.271 | 53 / 60 / 187 |
| thresholds abs 0.03, n 2, hold 3.0 | 0.093 / 0.121 / 0.198 | 62 / 69 / 213 |
| same + clean wheel sigma x3 while VO is fresh (**v2**) | **0.066 / 0.092 / 0.136** | 63 / 70 / 214 |
| same + sigma x4 | 0.074 / 0.086 / 0.124 | 63 / 70 / 215 |
Why the extra wheel de-weighting: the EKF treats the 100 Hz wheel twist as white noise with sigma 0.02 m/s per
message, but its errors are time-correlated (scrub during steer transitions, sub-threshold slip, the stall onsets
before the gate trips), so in normal driving it out-weighs the 10 Hz VO (info 2.5e5 vs 1.6e5 per s) although VO is
far more accurate over distance. v2 = `ref_gate_base_scale` 3 (only while a reference arrived within 1 s; without
VO nothing changes) + abs 0.03 / n 2 / hold 3 s. These are now the slip_odometry code defaults of the ref_gate_*
parameters (ref_gate itself still default false). Gate-on time with |wheel speed - GT speed| < 0.03 m/s ("false",
mostly the hold after a stall while both read 0): 15 / 11 / 47 s; harmless while VO is good (the EKF follows VO).
Selftest updated (agree: sigma = 3 x 0.02, stall: 3 m/s, release after 5 s): PASS.

Gates from here on run v2.

### gate_rt_island_idealplanner_slipfix2_g1 (island ideal_planner + fix v2; 10:25-10:48)
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 |
| GT err m | 0.10 | 0.13 | 6.70 | 14.13 | 21.90 | 12.77 | 6.46 | 12.48 | 20.27 | 13.09 |
| EKF err m | 0.04 | 0.12 | 0.18 | 0.20 | 0.20 | 0.20 | 0.33 | 0.33 | 0.33 | 0.33 |
Nav2 2/10, GT <= 0.10: 1, <= 0.25: 2 (before: Nav2 10/10, GT 1 / 1, EKF error up to 6.7 m).
- Same picture as the ideal gate: G3 reversed blind into the raised pad at (-7.09, -7.21), pitch 3.7 deg, could not
  get off it (progress checker 105); then the 204 cascade. Localisation honest all run (EKF error <= 0.36 m).
- Counterfactual on the same recorded inputs (validated replay; live fused EKF 0.341 m = replay 0.341 m): the
  DEFAULT chain (/odom + gyro) would have ended **28.1 m** off on this run (/odom wheel path 46.3 m vs GT 17.4 m).
- Residual 0.34 m is VO-limited here: VO's own integrated pose ended 0.19 m off, VO twist + gyro alone 0.28 m
  (150 VO twists rejected by the EKF's 4 sigma gate; without that gate 0.29 m). No further tuning.

### gate_rt_island_ideal_slipfix2_g1 (island ideal + fix v2; 10:48-11:10)
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 |
| GT err m | 0.06 | 0.19 | 6.41 | 13.28 | 20.61 | 11.68 | 6.72 | 12.57 | 20.43 | 13.16 |
| EKF err m | 0.03 | 0.20 | 0.62 | 0.62 | 0.62 | 0.62 | 0.66 | 0.66 | 0.66 | 0.66 |
Nav2 2/10, GT <= 0.10: 1, <= 0.25: 2 (before: Nav2 10/10, GT 0 / 0, EKF error up to 20.4 m).
- G3 pad push again, then the 204 cascade (as v1 and the ideal_planner gate).
- Counterfactual on the same inputs: default chain **27.7 m** off; live fused EKF 0.667 m = replay 0.667 m.
- Residual is VO-limited: VO's integrated pose ended 0.28 m off, VO twist + fused gyro alone 0.63 m. The error grows
  in two driving phases (t ~40-60 s and ~140-180 s from the start, while the robot works round the pad). In those
  windows VO body speed differs from GT by 0.007-0.008 m/s on average (about 0.07-0.08 m per 10 s). Standing still,
  the difference is 0.001 m/s. So this is VO scale/drift on the rough pad face, not wheel leakage. Not tuned further.
  To bound it, the filter needs an absolute reference (SLAM/lidar map, or landmarks).


## 5. Does it make sense on the real robot?
- Sensors: the gate needs the D435i colour + depth (realsense aligned depth: `depth_topic` /
  `depth_info_topic` overrides are already in localization_sources.yaml comments) and the 3 x BMI088 (/imu/{a,b,c}/data,
  hardware.yaml) for imu_fusion's /imu/data_fused; the BNO055 stays /imu/data for the default EKF and attitude users.
  No ground truth anywhere in the estimator (GT only in slip_rec.py, which only the bag reads).
- CPU: VO 8-15 ms per processed frame at 10 Hz on this laptop (cpu_ms_mean in /visual_odom/info), slip_odometry and
  the gate are O(1) per joint_states message (the gate only averages <= 2 s of wheel twists per VO frame).
- JGB37-520 encoder motors: with the torque-limited motor the pad push stalls instead of spinning (rt_island_330: EKF
  error <= 0.045 m), so the ideal-motor pad push overstates the real problem; but real slip exists (loc ramp5/6
  on sand: wheel odometry 1.25 m off, VO 31-47 mm) and an encoder wheel that spins against a step or on a loose patch
  is the same signature. The v2 gate thresholds (0.03 m/s or 20 % of speed or 3 sigma_ref, on 2 references in a row, held 3 s) sit near the sim VO noise (normal-driving disagreement p99 0.042 m/s, so single-frame exceedances happen and the 2-frame persistence plus the 20 % term carry the false-alarm burden; measured false gate-on time 11-47 s per run, mostly the 3 s hold after a real stall). That is harmless while VO is good, because the EKF then follows VO. On the real D435i (rolling shutter, motion blur, auto-exposure) the VO covariance is larger, so ref_gate_k x sigma_ref takes over, and references with sigma above ref_gate_sigma_max 0.05 m/s are ignored. ref_gate_base_scale 3 also makes the clean wheel twist 3x less trusted whenever VO is fresh: the right call if VO is as good as in sim, worth re-checking on the robot (set 1.0 to disable). Check on the robot: /odom_slip/info gate_events while driving normally on asphalt should stay near 0, and the gate-on fraction should be small.
- Failure modes: (1) VO lost (dark, texture-poor, lens covered): no reference -> the old behaviour (wheels + gyro),
  never worse than today; (2) VO wrong but confident (a person walking past close to the camera, plain walls). The maze gate showed this for real (section 7). v3 handles it with three checks: VO frame-to-frame plausibility and source health, the VO yaw rate cross-checked against the gyro, and wheels-faster-than-VO only. A residual risk remains: a VO that is smoothly and consistently wrong in translation with a correct yaw rate would still pass. The 2-frame persistence and the EKF's own 4-sigma VO gate limit the damage. (3) two-d_mode: on the 5 deg
  island shores the planar projection error is 1 - cos(5 deg) = 0.4 % of distance, negligible next to slip.
- Not changed: swerve_driver.py (another agent owns it), safety limits, motor model, costmap rules. A driver-side
  improvement worth doing (described, not done): publish the per-wheel effort / current-limit flag so slip_odometry
  can down-weight a wheel that sits at its torque limit with ~zero speed (the stalled-wheel half of the pad push)
  even when VO is unavailable; on the robot the VNH5019 current sense provides it (slip_odometry already reads
  /motor_model/state and /terrain/wheel_states when they exist).

Selftests re-run 11:13 after all edits: slip_odometry.py --selftest PASS (gate_agree sigma 0.060, gate_stall 3.04 m/s, gate_release 0.060), lidar_odometry.py --selftest PASS. Note: regress quick does not exercise localization_mode:=fused or these two selftests (offline.py runs only imu_fusion's); the default chain (swerve_odometry + ekf.yaml) is untouched by this work.

## 6. Regress quick (11:10-11:35)
`regress/run_regress.sh quick` -> reports/20261212_111050.md: verdict **PASS, 229 PASS, 0 FAIL, 34 NEW**
(same as 20261212_042534.md: 229 PASS 0 FAIL 34 NEW). Stages offline 85 s, vc 771 s, yos 695 s, all rc 0.
(Regress does not run localization_mode:=fused, see section 5, so this mainly confirms nothing else moved.)

## 7. Maze ideal gate with the fix (started 11:37)
Same command as gate_rt_maze_ideal_g1 (MODE=maze, slam_toolbox, same goals/LAUNCH_EXTRA) + LOC_ARGS as the island
gates. Tag gate_rt_maze_ideal_slipfix2_g1 (11:37-12:01).
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | SUCC | ABOR 206 | ABOR 208 | ABOR 206 | ABOR 204 | ABOR 204 | ABOR 204 | SUCC |
| GT err m | 0.90 | 0.75 | 0.94 | 2.69 | 4.49 | 0.24 | 10.41 | 14.38 | 16.68 | 2.78 |
| EKF err m | 0.64 | 0.46 | 0.36 | 0.74 | 1.64 | 3.46 | 3.40 | 3.45 | 3.44 | 4.06 |
**REGRESSION**: Nav2 4/10, GT <= 0.10: 0, <= 0.25: 0 (baseline gate_rt_maze_ideal_g1: 7/10, GT 4 / 5, EKF err <= 0.94).

Cause, from the bag (validated replay: live fused EKF 4.04 m final = replay "slip+VO on the recorded gated /odom_slip"
4.04 m; the same inputs WITHOUT the gate 0.195 m; default chain 0.33 m):
- In the maze the D435i VO is garbage while it claims to be confident: body-speed error vs GT mean 0.32 m/s
  (p95 0.99) at a GT mean speed of 0.14 m/s, with sigma 0.03-0.08 m/s. Frame-to-frame the VO twist jumps by 0.5 m/s:
  |dv/dt| between frames p50 1.9 m/s^2, 57 % of frames > 1.5 m/s^2 (GT p99 0.74 m/s^2). On the island the same
  number is p50 0.01 m/s^2, 0.1-0.5 % of frames > 1.5 m/s^2. Likely plain, close maze walls (aperture problem /
  depth near the minimum range). Not investigated further here (VO is not this task).
- All 290 gate exceedances in the maze were VO-wrong and none were wheel-wrong (classified by GT). The gate tripped
  19 times, for 101 s in total, and excluded wheels that matched GT to 0.01 m/s. The EKF then followed the bad VO:
  +1.2 m in the first 4 s of the run, and +0.8 m at t ~330 s. In the island bags, every exceedance was wheel-wrong
  (wheels faster than VO by 0.12 m/s, VO yaw rate = gyro to < 0.001 rad/s).
- This is the "VO wrong but confident" failure mode listed in section 5, now seen for real.

Fix v3 (slip_odometry.py, all inside ref_gate, so ref_gate:=false behaviour is unchanged). Three plausibility checks
on the reference before it may exclude the wheels:
1. Source health: a frame whose twist changed faster than `ref_gate_acc_max` 1.5 m/s^2 since the previous frame is
   implausible. The source is used only if it has >= `ref_gate_health_min` 10 frames in the last
   `ref_gate_health_s` 3 s, with <= `ref_gate_health_max` 10 % of them implausible, and the current frame is
   plausible.
2. Yaw cross-check with a third sensor: the reference yaw rate must match the mean gyro over the same interval
   within `ref_gate_wz_tol` 0.02 rad/s.
3. Direction (`ref_gate_faster`): a disagreement counts only if the wheels report MORE speed than the reference
   (traction slip).
A rejected reference resets the persistence counter and does not count as "fresh", so it does not trigger the
ref_gate_base_scale de-weighting either. The rejects are counted in /odom_slip/info gate_rejects. The selftest
gains gate_vo_bad (reference yaw rate contradicts the gyro), gate_ref_faster and gate_jitter (reference toggling
0 / 0.4 m/s): no gate in any of them. PASS.

Offline replay with v3 (final fused-EKF error vs GT; the gate-on time is in brackets):
| bag | v2 (live/replay) | v3 |
|---|---|---|
| gate_rt_maze_ideal_slipfix2_g1 | 4.04 m (101 s) | **0.20 m** (0 s; no gate: 0.195, default 0.33) |
| gate_rt_island_ideal_slipfix2_g1 | 0.667 (223 s) | 0.672 (220 s) |
| gate_rt_island_idealplanner_slipfix2_g1 | 0.341 (258 s) | 0.342 (256 s) |
| slip_ideal_g123_r1 | 0.066 (62 s) | 0.066 (62 s) |
| slip_ip_g123_r1 | 0.092 (70 s) | 0.090 (66 s) |
| gate_rt_island_ideal_slipfix_g1 | 0.136 | 0.175 (204 s) |
Intermediate steps on the maze bag: wz + direction checks alone gave 0.81 m (3 events, 15 s). Adding the health
check without a minimum history gave 0.88 m: one event at start-up, before any history. With the minimum history
it gave 0.20 m. Installed 12:21. The v2 file is kept as results/slip_odometry.py.slip12_v2, and the original as
results/slip_odometry.py.pre_slip12. Regress quick does not run slip_odometry, so the regress result in section 6
still stands.

### gate_rt_maze_ideal_slipfix3_g1 (maze ideal + fix v3; 12:22-13:05)
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | SUCC | ABOR 105 | SUCC | SUCC | SUCC | SUCC | CANC (200 s) | SUCC |
| GT err m | 0.07 | 0.11 | 0.01 | 0.01 | 0.07 | 0.11 | 0.06 | 0.10 | 7.28 | 0.03 |
| EKF err m | 0.04 | 0.16 | 0.43 | 0.43 | 0.38 | 0.41 | 0.51 | 0.58 | 0.51 | 0.49 |
Nav2 8/10, GT <= 0.10: 5, <= 0.25: 8 (baseline 7/10, GT 4 / 5, EKF error <= 0.94; v2 4/10, 0 / 0). No regression.
Slightly better than baseline on this single run, but only one run each, so read it as "no regression", not as a
gain. G9 was cancelled at 200 s (planning, as in the baseline's G9). G4 was aborted (105) with the robot 0.01 m from
the goal.

### gate_rt_island_ideal_slipfix3_g1 (island ideal + fix v3; 13:05-13:20)
| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| status | SUCC | SUCC | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 | ABOR 105 | ABOR 204 | ABOR 204 | ABOR 204 |
| GT err m | 0.24 | 0.38 | 6.04 | 12.91 | 20.28 | 11.32 | 6.72 | 12.94 | 20.69 | 13.57 |
| EKF err m | 0.03 | 0.25 | 0.59 | 0.61 | 0.61 | 0.61 | 0.67 | 0.69 | 0.68 | 0.68 |
Nav2 2/10, GT <= 0.10: 0, <= 0.25: 1. Localisation matches v2 (EKF error <= 0.69 m vs v2 0.66 m). Live final
0.693 m = replay 0.691 m. The gate was active 245 s in 10 events, so the v3 checks did not weaken it on the island.
The default chain on the same inputs would have been **27.3 m** off. G1 GT 0.24 m with EKF 0.03 m: the robot stopped
inside the goal tolerance. G2 0.38 m: EKF error 0.25 m there, the VO-limited residual (v2 run: 0.19 / 0.20 m).
The run-to-run spread of the GT counts (v2 1 / 2, v3 0 / 1) comes from that residual, not from the gate.

## 8. Summary

**Cause.** In the RoboTerrain rubicon/island stack the pose Nav2 uses is the robot_localization EKF on wheel
odometry plus gyro only (no SLAM, static map->odom). On the island the robot reversed blind into the raised pad and
stalled there. The front wheels sat at the 1.5 N.m effort limit; the rear wheels spun at 0.22-0.28 m/s with the body
at 0.001 m/s for 64 s. swerve_odometry's fit-rms covariance inflation (4-9x) cannot reject this. With the wheels as
the only translational velocity source the EKF integrates them whatever their covariance: 6.6 m of drift in that
episode, 20 m over the gate. On the ideal_planner run a trimesh snag (right wheels at the effort limit, left wheels
spinning) gave the 4 m G2 creep. Nav2 then reported SUCCEEDED at the drifted pose.

**Fix** (opt-in localisation mode, no ground truth, sensors the real robot has):
`localization_mode:=fused fused_sources:=slip,visual slip_gate:=true`. This is the fused EKF on slip_odometry plus
D435i visual-odometry twist plus the fused-IMU gyro. slip_odometry gets an exteroceptive slip gate
(fault detection and exclusion against VO, as on MER):
- while VO disagrees with the wheels for 2 frames in a row, the wheel twist is excluded for 3 s after the last
  disagreement;
- while VO is fresh, the clean wheel twist is weighted 3x less;
- (v3) a reference is used only if it is healthy (frame-to-frame plausible), its yaw rate matches the gyro, and the
  wheels are the faster of the two.
The slip_gate launch default is true, but it only acts in fused mode with a visual source, so the default mode is
unchanged. The harness and campaign default (LOC_ARGS unset = default chain) is NOT changed. Switching the RT gates to
the fused chain is a decision for the caller or user.

**Before / after** (Nav2 k/10; GT <= 0.10 / <= 0.25 m counted over SUCCEEDED goals; max EKF error vs GT):
| gate | before (default chain) | after |
|---|---|---|
| island ideal | 10/10, 0 / 0, 20.4 m (all false successes past G2) | v3: 2/10, 0 / 1, 0.69 m (v2: 2/10, 1 / 2, 0.66 m) |
| island ideal_planner | 10/10, 1 / 1, 6.7 m | v2: 2/10, 1 / 2, 0.33 m (v3 offline on this bag: 0.342 m, same) |
| maze ideal | 7/10, 4 / 5, 0.94 m | v3: 8/10, 5 / 8, 0.58 m (v2: 4/10, 0 / 0, 4.06 m - fixed by v3) |
| default chain, same island inputs (replay) | 27.3-28.1 m final | - |
Regress quick: PASS, 229 PASS 0 FAIL 34 NEW (= 20261212_042534). Regress does not cover fused mode or slip_odometry.

**Remaining issues** (not localisation, or out of scope here):
1. Island G3: the robot reverses blind into the 0.12 m raised pad and cannot get round it (105 / timeout). The
   front-only depth camera means MPPI reverses into unseen cells (RT_GATES open item 2). Now honest, not hidden.
2. The 204 GOAL_OUTSIDE_MAP cascade after a failed leg (RT_GATES open item 5) makes island k/10 mostly a G3 metric.
3. Residual 0.3-0.7 m over ~400 s on the island is VO-limited: VO speed error 0.007 m/s while working round the pad
   face. Bounding it needs an absolute reference (SLAM / lidar map, landmarks).
4. VO is broken in the maze: speed error 0.32 m/s, frame-to-frame jumps of 0.5 m/s at sigma 0.05. Worth its own
   investigation (close plain walls, depth min range, feature count) in visual_odometry.py. With v3 the gate ignores
   it, and the EKF's 4-sigma gate rejects ~half its twists.
5. 2D lidar odometry on open/tilted terrain: no returns, or ground strikes when pitched. After a 100 s outage the
   stale keyframes matched ground and jumped 12 m (sh_fused). lidar_odometry `reseed_gap_s` (default 0 = off) is
   implemented and selftested but not tested live, so keep fused_sources:=slip,visual outdoors for now.
6. Trimesh contact snags (ideal_planner t 9.5-12.5 s; body yawed -29 deg, GT stationary, half the wheels at the effort
   limit) are probably a bullet trimesh artefact; they cost 0.5 m at G1 in the default chain.
7. Driver-side suggestion (not done; another agent owns swerve_driver.py): publish per-wheel effort / current-limit
   flags so slip_odometry can down-weight a wheel at its torque limit with ~zero speed even without VO.
8. Real robot: check /odom_slip/info gate_events and gate_rejects on asphalt and grass, and whether
   ref_gate_base_scale 3 / ref_gate_wz_tol 0.02 / ref_gate_acc_max 1.5 suit the real D435i noise (section 5).

**Files changed** (backups in ~/swerve_metrics/masqiller_tests/results/):
- ~/ros2_ws/src/masqiller_localization/scripts/slip_odometry.py - ref_gate (+ v3 checks), selftest
  (backup slip_odometry.py.pre_slip12 = original, slip_odometry.py.slip12_v2 = before v3)
- ~/ros2_ws/src/masqiller_localization/launch/fused_localization.py - slip_gate / slip_gate_refs (fused_localization.py.pre_slip12)
- ~/ros2_ws/src/masqiller_navigation/launch/localization.launch.py - args slip_gate (default true, fused mode only),
  slip_gate_refs (localization.launch.py.pre_slip12)
- ~/ros2_ws/src/masqiller_localization/scripts/lidar_odometry.py - reseed_gap_s (default off) (lidar_odometry.py.pre_slip12)
- planning/nav_test.py - LOC_ARGS env (nav_test.py.pre_slip12); planning/run_rt.sh - records LOC_ARGS (run_rt.sh.pre_slip12)
- New tools in planning/: slip_trace.py, slip_rec.py, slip_shadow.launch.py, slip_analyze.py, slip_replay.py, slip_counts.py.
All installs are symlinks, so no rebuild was needed.
