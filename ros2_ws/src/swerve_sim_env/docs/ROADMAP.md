# Masqiller: roadmap from simulation realism to RL

This roadmap extends `ROS_WORKFLOW.md` (Phases 1–9). It adds the realism gates that the simulation must pass first, the reconfiguration work (width, height, stuck-wheel recovery), and the research questions that come out of it.

The goal is a simulation that predicts what the real rover will and will not manage in Yosemite-type terrain and the RoboTerrain courses. Every claim of "realistic" has to be backed by a measurement.

---

## 0. Three facts that shape the whole plan

1. **RTF is speed, not realism.**
   - A real-time factor of 1.0 means the sim runs as fast as the clock. It does not make the physics any more correct.
   - RTF matters for three things: sensor timing in the ROS stack, hardware-in-the-loop, and how much data you can collect.
   - Realism comes from *calibrated parameters*: motors, friction, springs, mass, sensor noise and latency.
2. **The sim can only be as real as the measurements you feed it.**
   - Today every physics number is a datasheet value or an estimate (wheel μ = 1.0, spring from the CAD, motor effort caps).
   - Measure the real robot (or one corner module on a bench) *early*, in parallel with the software work, not at the end.
3. **Gazebo has rigid ground.**
   - Wheels do not sink, and sand does not flow around them. A wheel can still drop into a *geometric* ditch, a hole or a gap between rocks, and get stuck, and Gazebo models that well.
   - "Dug into soft sand" will not happen in Gazebo without extra work (Gate A6).
   - Say this explicitly in any paper.

---

## Stage A: Simulation realism gates (before LiDAR, IMU, Nav2 or vision)

Each gate has a pass criterion. Do not build autonomy on a sim that fails one: the autonomy would learn the sim's mistakes.

| Gate | What is checked | Pass criterion | Status (11 Dec 2026) |
|---|---|---|---|
| **A1 Model = CAD** | Joint placement, axes, limits, masses, CoG, collision shapes | Joints within 2 mm of the CAD; mass within 1 %; CoG shift vs width/height tabulated | **Pass.** Joint audit done; arm pivots corrected (205 → 195.2 mm); 14.957 kg; real CAD meshes. CoG table done (`~/swerve_metrics/masqiller_tests/a7/RESULTS.md`): CoG 174.9 / 191.7 / 208.5 mm above the ground at lift 0 / 40 / 80 mm; the width does not move it. |
| **A2 Every DoF works** | Width (left/right), 10 belt-cascade stages, 4 lifts, 4 steers, 4 springs, 8 4-bar arms, 4 wheels | Each moves through its range under load; cascade stages at 0.25/0.5/0.75 of the arm travel; arms follow the springs | **Pass in sim (flat + bumps).** All 18 follower joints move; stages exact at end of travel (≤ 4 mm lag while moving); springs no bottoming, settle 0.7 s. Fix found: the driver must feed the width speed into the wheel kinematics, or tyres scrub and the sides compress unevenly (14 cm drift → 0.3 cm). Lifts fixed (DART limit/servo order): 0 → 80 mm in 6.7 s, body +80 mm, level. *Real-robot check of belt friction/backlash still to do.* |
| **A3 Numerically healthy** | Rest jitter, creep, step-size convergence | Jitter < 0.1 mm, no creep on an 11° slope; results change < 5 % when the step is halved | **Pass.** Jitter 0–0.4 mm, creep ≤ 1.3 mm. Halving the step changes moves by 1–3 % (spin 5.6 %). |
| **A4 Performance** | RTF with the sensors the stack needs | RTF ≥ 0.9 headless on the flat world, ≥ 0.7 on Rubicon/Yosemite | **Fail.** Benchmark done (`rtf2.sh`, `rtf3.sh`), but on a busy machine (load average 13–26), so the values are rough. Flat world, RTF at rest / driving: all sensors + full cascade 0.49 / 0.43; cascade as 3 stages 0.57 / 0.53; cascade off 0.69 / 0.63; no sensors 0.55 / 0.51; 2 ms step + stages 1.04 / 0.51. Rubicon: ODE 0.37 / 0.35, Bullet 0.38 / 0.37 (the sinking fix costs no speed). The no-ToF case ran at load 23 and is not usable. No configuration reaches 0.9 while driving. In progress: a cropped Yosemite world (`world:=yosemite_core`, target ≥ 0.9). |
| **A5 Actuators are real motors** | JGB37 torque–speed curve, current limit, gear friction; NEMA17 torque at speed; lead-screw lift that does not backdrive; command latency | Step and ramp responses match the bench within 10 % | **Sim model done; calibration not started.** DC torque–speed line, current limit, winding heating, 13 JGB37-520 variants (`motor_model:=true`, `motor_variant:=`); default is the real motor, JGB37-520 12 V 330 rpm (1:18.8). Power chain: 3S LiPo (voltage curve, 3.3 V/cell cut-off, 2.2 Ah assumed) and L298N driver (1.9 V + 0.65 Ω·I drop, 2 A per channel). **Bug fixed 11 Dec:** `effort_scale: 2.0` doubled every static wheel load (on the 5° board the true 0.128 N·m per wheel was read as 0.255 N·m); now only the inertial term is scaled (`inertial_effort_ratio: 0.5`). All motor slope results before the fix are void. After the fix the sim agrees with the hand limit asin(4·τ_stall / (m·g·r)): vendor torque 0.108 N·m → 4.2° calculated, sim stalls on 5°; realistic gearbox (η 0.6, 0.218 N·m) → 8.5° calculated, sim climbs 5° and stalls on 10°. Same pattern with the L298N in the chain. 107 rpm (1:56) on the L298N: in progress. **Finding:** the 330 rpm gearing is too fast for this robot (see the C1 slope ladder in REPORT.md). Lift speed modelled by `lift_actuator.py`. The gate itself needs the bench test (`a5/fit_motor.py`). |
| **A6 Contact and terrain** | Wheel friction per surface, slip vs load, lateral slip vs steer angle, terrain zones | Slip-vs-slope and drawbar-vs-slip curves match real tests within 15 % | **Partial: sim model done, calibration not started.** 9 surface presets (`surface:=grass` etc., literature μ and slip, uncalibrated); in the sim the robot slides at tan(slope) ≈ μ for every preset and slip follows the model. **Wheel sinking on Rubicon fixed:** the 4 RoboTerrain worlds now use the Bullet contact checker; worst / mean wheel penetration over a drive 4.2 / 0.6 mm (ODE: 39.2 / 14.8 mm; sphere wheels on ODE: 39.6 / 10.1 mm). Driving re-checked on Bullet: forward 96 %, reverse 99 %, crab 100 %, diagonal 98 %, spin 99 %. Not yet checked: Yosemite (mesh ground, still ODE). On Yosemite a preset replaces the per-zone friction, so use `surface:=default` there. Yosemite soil (built for the old 150 mm-wheel rig) still gives 58–69 % slip for 80 mm wheels; unproven until a real grass pull test. The gate needs real drawbar tests. |
| **A7 Stability envelope** | Tip-over and slide angles for each width/height | Sim tip angle within 2° of the analytic support-polygon/force-angle value, for 3 widths × 3 heights | **Pass in sim; real tilt board not started.** Sim tilt test within 0.6° of the spring-aware model in 18/18 cases (gate 2°). The rigid textbook formula is off by up to 3.1° in narrow roll because the springs let the body lean 6–8° first. Tip angles for a real rounded tyre, lift 0 / 40 / 80 mm: side slope narrow 28.4 / 25.8 / 23.5°, mid 51.6 / 49.0 / 46.6°, wide 61.7 / 59.5 / 57.4°; fore/aft 35.3 / 32.5 / 30.1° at any width (281 mm wheelbase). Operating limits with a 10° reserve: side slope narrow 18 / 16 / 13°, mid and wide about 30° (grip-limited); fore/aft 24 / 22 / 20°. The DoF-demo flip on Rubicon was reproduced on Bullet (the robot drove onto a 41° nose-down spot, past its 35° limit) and is prevented by the stability guard (D1). Slow-drive levelling: on by default inside the leveller up to 0.15 m/s; roll and pitch while driving about halved compared with the old hold; no tip in 11 runs. |
| **A8 Sensor realism** | Noise, bias, rate, latency, mounting | Noise from real Allan-variance (IMU) and still captures (lidar, ToF); latency added | **Sim side done; real captures not started.** Datasheet noise (`sensor_noise:=datasheet`); measured in the sim within 1–3 % of the config. Gazebo's IMU orientation stays perfect even with noise on, so an attitude filter (`imu_complementary.py`, `imu_filter:=auto`) now feeds the leveller. Sensor suite changed on 11 Dec: RPLIDAR A1M8 2D lidar (`lidar:=2d`, 0.02 m Gaussian range noise; Gazebo cannot make it proportional to range) instead of the Unitree L2; 3 × BMI088 (`imu_config:=triple`) with the fusion node `imu_fusion.py` (offline self-test passes, see REPORT.md); D435i at the front plus a rear camera (mount under study). Real Allan variance and still captures later (`a8/CAPTURE_PROCEDURE.md`). |
| **A9 Environment** | Wind, battery sag, temperature, lighting | Battery-voltage model feeding motor speed/torque; sun position for the test site | **Partial.** Wind re-test valid (the first test pushed on a link that no longer exists, so it applied no force): side force 9.2 / 37 / 83.2 N (10 / 20 / 30 m/s) gives 0 mm drift and no measurable roll at rest; driving at 0.3 m/s with 37 N: no side drift or heading change. Consistent with the hand check (grip limit about 140 N). The sim tyres have no sideways give, so real drift will be slightly higher. Battery sag is in the motor model (A5). Not started: temperature (Gazebo has none; add as motor/battery derating), sun position. |
| **A10 Validation protocol** | The same courses in sim and real | 6–10 canonical courses defined *now*: slope ladder, side slope, 60 mm step, ditch, narrow gap, loose patch, Rubicon segment | **Done (definition + sim world).** C0–C9 + C9R in `docs/VALIDATION_COURSES.md`; world `worlds/validation/validation_courses.sdf` (installed). |

**Order:** A4 first (it slows every later test), then A2, A3, A7. A5, A6 and A8 run as soon as hardware exists. A10 is written early and used from then on.

### Field-test rig to build now (cheap, high value)

- **One corner module on a bench**, with a current sensor and an encoder. It gives:
  - the drive torque–speed curve and steer speed under load (A5);
  - spring rate and damping from a drop test (A2/A6).
- **Single-wheel drawbar test** on your real surfaces: a spring scale and a phone video give slip vs pull (A6).
- **Tilt board** for the static tip angle (A7).

---

## Stage B: State estimation and mapping (`ROS_WORKFLOW.md` Phases 3–5, extended)

Sensors since 11 Dec 2026: RPLIDAR A1M8 2D lidar (replaces the Unitree L2), 3 × BMI088 IMUs fused by `imu_fusion.py`, D435i at the front plus a rear camera, 8 × VL53L1X ToF. Compute: Jetson Orin Nano Super 8 GB + Teensy 4.1 (binary serial protocol v2 over USB). The Phase 2–6 results below were measured with the old L2 pipeline (`/lidar/points` → `cloud_to_scan.py` → `/scan`) and sensor noise off.

| Gate | Work | Pass | Status (11 Dec 2026) |
|---|---|---|---|
| B1 IMU + EKF | robot_localization: wheel odometry (vx, vy, wz) + IMU. Covariance inflated during module swings (already in the odometry node). With three IMUs the EKF will read the fused output of `imu_fusion.py` (launch wiring pending). | Spin-in-place yaw error < 1°; the 4.5 cm drive-and-turn error from Phase 2 halves | **Pass, noise-free only.** Spin 2 turns: yaw error 10.3° (wheels) → 0.15° (EKF). Drive-and-turn: 7.3 cm → 0.5 cm. The EKF fuses the gyro only, because Gazebo's IMU orientation is ground truth. **Re-test pending** with `sensor_noise:=datasheet`, the attitude filter and the triple-IMU fusion. |
| B2 LiDAR | `/scan` straight from the RPLIDAR A1M8 (sim: `lidar:=2d`, 1450 samples at 5.5 Hz, 0.15–12 m; robot: Slamtec `sllidar_ros2` built from source, no apt package for Lyrical). The scan plane sits about 0.53 m above the ground (mount study), so the A1M8 sees walls and posts only; kerbs, steps and the ground are left to the D435i and the ToFs. | Scan overlays the world with no drift at rest | **Pass with the old L2 → `/scan` pipeline** (posts within 0.2–0.9 cm, outlines within 3–4 cm, no drift over 10 s at rest). **Not yet run with the A1M8** (the nav launch files already take `lidar:=2d`). |
| B3 Localisation for terrain | 2D SLAM (slam_toolbox) + EKF where the ground is flat enough. On rough ground (Yosemite, RoboTerrain) a 2D lidar is not enough: use visual-inertial odometry from the D435i + the fused IMUs (candidates: Isaac ROS Visual SLAM on the Jetson, OpenVINS; check ROS 2 Lyrical support), fused into the EKF. | Drift < 1 % of distance on a 50 m loop | **2D SLAM partial:** walled flat world pass (≤ 6.3 cm along the loop; three walls 98–100 % mapped, the fourth 57 %); plain flat world with few features fail (0.11 m / 2.5° at loop end). Map saved in `~/swerve_metrics/maps/`. **VIO not started.** 50 m loop not run. |
| B4 Elevation map | From D435i depth (the 2D lidar cannot see the ground): elevation_mapping_cupy on the Jetson GPU, or grid_map; height, slope, roughness, step layers | Map heights within 2 cm of the Gazebo terrain mesh | **In progress** (planning agent: `masqiller_navigation/scripts/elevation_mapper.py`). Not yet tested against the gate. |
| B5 Proprioceptive terrain signals | Per-wheel slip (wheel vs EKF velocity), motor effort, spring deflection, roll/pitch, ToF ground clearance | Slip detector flags a stuck wheel in < 0.5 s in sim | **In progress** (stuck/slip detection agent, started 11 Dec). No result yet. |

---

## Stage C: Navigation (Phase 6, adapted to a shape-changing robot)

1. **Nav2 MPPI controller with `motion_model: Omni`** and Smac (2D or State Lattice with omni primitives).
   - *Status 11 Dec:* **running in sim, partial.** MPPI Omni with `vx_max` 0.30 m/s. Flat test world, 10 goals: Nav2 reported 6/10 succeeded; goals 1–4 ended 6–10 cm from the goal (ground truth). A 60 mm kerb is seen only by the ToFs at < 0.4 m, the robot dithers there, odometry drifts about 0.5 m, and the later goals fail or end 0.8–1.0 m off. Fix (D435i depth in the costmap, then a re-run of the 10 goals) in progress.
2. **A traversability costmap layer** fed by the elevation map. Nav2 has no standard one, so write it; that is also a publishable engineering contribution.
   - *Status 11 Dec:* **in progress** (`masqiller_terrain_layer`, planning agent): slope, step and roughness, with the A7 stability limits and the A5 motor limits. Not tested yet.
3. **A dynamic footprint** that follows the measured width, published on `/local_costmap/footprint`. Nav2 supports a dynamic footprint, which removes the "lock the width" rule in the current workflow.
   - *Status 11 Dec:* **in progress** (`footprint_publisher.py`, planning agent). Not tested yet.
4. Collision monitor plus the ToF cliff layer, as in the workflow.
   - *Status 11 Dec:* **partial.** The ToFs have their own costmap layer. Platform edge (250 mm drop) at 0.3 m/s: the robot stayed on the platform in all 3 saved runs, but with no margin to spare (in the last run its wheel contact points reached 14–26 mm past the edge line). At 0.45 m/s it drove over the edge: the current cliff ToFs see only 4–13 cm ahead. Navigation speed is therefore capped at 0.3 m/s. The mount study proposes one cliff ToF per wheel on its own track, 60° down (`sensor_mount:=v2`): a hole is seen 0.17 m (lift 0) / 0.20 m (lift 80) before the wheel reaches it, against 0.09–0.12 m needed to stop from 0.3 m/s. Not yet tested in a drive.
5. **Gate:** 10 goals on each of Rubicon and a Yosemite meadow-to-talus route. Report success rate, time and minimum stability margin.
   - *Status 11 Dec:* **not started** (comes after items 1–3 pass on the flat test world).

---

## Stage D: Reconfiguration and recovery, model-based first (the heart of the robot)

Build a hand-designed controller *before* vision and RL. It is the baseline every later method must beat, and it shows what the mechanism can physically do.

1. **Stability monitor:** compute the force-angle stability margin (Papadopoulos & Rey, ICRA 1996) live from the IMU, the joint states and the CoG table (A1).
   - **Done (10 Dec 2026): the stability guard** (`masqiller_description/scripts/stability_guard.py`, `stability_guard:=true`, off by default for now). Live tip margin per edge from the IMU, width and lift, using the A1/A7 table (matches A7 within 0.8°). Below 15° of margin: slower, no narrowing, no large steering swings, no spins. Below 5°: stop (widening and a slow straight back-out along the last travel direction still allowed). Test: the Bullet replay that flipped end over end now stops upright at 31° nose-down; normal Rubicon driving unchanged (96–99 % tracking).
2. **Width and height policy:** choose width/height from slope, roughness, step height and passage width (elevation map), plus the live margin. Examples:
   - widen on side slopes;
   - narrow for gaps;
   - raise for steps and rocks;
   - lower for speed and stability.
   - *Status 11 Dec:* `masqiller_reconfig` (reconfig_policy + lift_arbiter; one writer per actuator). Elevation-map rules: widen on side slopes (tip(w,h) >= slope + 10 deg, capped at atan(mu)), narrow for gaps, raise for steps/rocks/ditches, speed governor until the configuration is reached; climb limit derived from motor_model.yaml (3.20 deg catalogue / 6.46 deg eta 0.6, 0.9 margin). 15 synthetic-terrain unit tests pass; sim probe (`research/reconfig_bt/`, domain 111) running.
3. **Stuck detection:** slip > threshold on one wheel, spring at full droop or a long downward ToF range, and body roll.
   - *Status 11 Dec:* **gate PASS** (`masqiller_recovery/terrain_proprioception.py`): stuck/stall <= 0.345 s, STUCK/BLOCKED <= 0.245 s, 0 false alarms over 4 sim matrices (ideal, degraded Teensy+VNH, L298N). Open: 4 false alarms under the realistic timing model (being fixed); ramp-rate skids need an absolute speed source.
4. **Stuck-wheel extraction behaviours** (your idea, and the likely main contribution):
   - lift or unload the stuck corner;
   - steer the other three wheels so their combined force points out of the ditch;
   - alternatively, push-pull or inchworm using width and lift (the telescopic arms can "inch").
   - **Gate:** extraction success over a grid of ditch depth (20–80 mm), width and friction. Compare with naive full reverse.
   - *Status 11 Dec:* RQ2 pilot started (`~/swerve_metrics/research/rq2_pilot/`): reverse, push-pull, lift-only, and lift + steer the other three wheels, in the C8 pit and the C5 ditch, with ideal and real motors. No results yet (its motor cases are being re-run after the A5 fix).
5. **Behaviour tree** that ties navigation, reconfiguration and recovery together (Nav2 BT recovery nodes).
   - *Status 11 Dec:* `mission_bt.py` on a minimal BT executor (py_trees not installed): safety > margin < 8 deg > stuck recovery (RQ2 strategy table) > three-wheel mode > navigate with a terrain gate. Waypoint backend tested offline; Nav2 backend written, untested.

---

## Stage E: Computer vision

1. Terrain segmentation from the D435i: start from a model pretrained on off-road datasets (RELLIS-3D, RUGD, GOOSE), then fine-tune on sim and real images.
2. **Self-supervised labels:** let the robot label terrain by what it *felt* (slip, vibration, spring travel), as in Wild Visual Navigation (Frey et al., RSS 2023) and "How Does It Feel?" (ICRA 2023).
3. **Anticipatory reconfiguration:** predict terrain 1–3 m ahead and change width/height *before* reaching it. **Gate:** smaller roll/pitch and slip spikes at terrain transitions than the reactive Stage D controller.
   - *Status 11 Dec:* map-based anticipatory (2.5 m) vs reactive (0.45 m) modes plus fixed_home / fixed_narrow_high baselines on `reconfig_mixed.sdf` (560 mm gap, 60 mm rock, 25 deg twisted side slope, C4 ditch). Run `mix1` queued; gate unmeasured. (Vision-based prediction comes later; this measures the value of anticipation itself.)
4. Sim realism for vision: sun position and time of day, textures from NAIP (already in Yosemite), and camera noise and exposure.

---

## Stage F: Integration on the real robot (Phases 7–9)

- Hardware plugin, bring-up ladder, then the Stage A10 courses on the real robot.
  - *Status 11 Dec:* hardware plugin and bring-up done (mock 13/13). **Firmware integrated** (`masqiller_hardware/firmware/masqiller_teensy`, one Teensy 4.1, binary protocol v2 with CRC): wheel_pi, safety core (104), AS5600 axes (106), 9-axis step DDA at 50 kHz, BMI088 ×3 at 400 Hz, INA226, one FSM (boot → home → ready → driving → fault/E-stop), EEPROM. Host tests 71/71 (power-up safe before the first CMD; E-stop GPIO → PWM 0 + EN off at 0 µs, poll fallback 0.7 ms; I²C 41 %). SIL (firmware on a pty + the real plugin + safety): homing 3.8 s (lift bottom-stop seek, steering absolute 20 ms), square odometry within 1.7 cm of truth over 3.8 m, SW E-stop 0.36 s, mushroom latched until `/safety/reset` then drives in 0.44 s, cmd_vel timeout 0.39 s, firmware heartbeat 100 ms. Not compiled for the Teensy yet (no toolchain installed); wiring and bring-up steps in `BRINGUP.md`.
  - Hardware baseline (11 Dec, fixed by the user): drive 4 × JGB37-520 12 V **330 rpm** (1:18.8, Hall encoder, 827 counts per wheel rev); 2 × Pololu Dual **VNH5019** drivers (current sense 0.14 V/A); NEMA 17 PR42HS40-1504-D for steering, lifts and width (STEP/DIR, TMC2209 assumed); AS5600 encoders on the steering and lift axes; 3 × BMI088; INA226; hardware E-stop (contactor); 3S LiPo; Jetson Orin Nano Super 8 GB + one Teensy 4.1 (hardware quadrature decoders, 1 kHz loops, binary serial protocol v2 over USB, not micro-ROS).
- Report the sim-vs-real gap per course: trajectory error, slip curves, tilt, success rate, energy per metre.
- Use the Sim2Real Correlation Coefficient (Kadian et al., RA-L 2020) across configurations.

---

## Stage G: Reinforcement learning (last)

- **Do not train RL in Gazebo.** It runs one world at 0.6 RTF on this laptop, while RL needs 10⁶–10⁹ steps.
- Port a *reduced* model (rigid body, the identified motors, springs, width/lift actuators, heightfield terrain) to **Isaac Lab** or **MuJoCo Playground / mjlab**.
  - On a 4 GB RTX 3050, MuJoCo-Warp or Isaac Lab without rendering is the realistic option.
  - Otherwise use a cloud GPU.
- Training recipe:
  - terrain curriculum (legged_gym style);
  - domain randomisation over the *measured* parameter ranges (A5, A6, A8);
  - teacher–student: the teacher sees privileged terrain, the student sees sensors.
- Evaluate the trained policy back in Gazebo with the full ROS 2 stack, then on the real robot.
- **Closest prior work:** Bouton et al. (NASA JPL), "Learning All-Terrain Locomotion for a Planetary Rover with Actively Articulated Suspension," arXiv 2606.06790 (2026).
  - A 4-wheel rover with active suspension, trained with RL plus terramechanics, transferred zero-shot.
  - It is your main baseline, and it argues *against* an explicit terrain classifier, so design the experiments to answer that.

---

## Research questions worth a paper

Novelty checked against 2018–2026 work on 10 Dec 2026; details and links in `~/swerve_metrics/research/LIT_CHECK.md`.

1. **Terrain-adaptive track width and height on a swerve base.** Novelty: moderate.
   - Does online width/height control driven by the elevation map raise the stability margin and the traversable side-slope, at an acceptable energy cost?
   - Frame it as "when is reconfiguring worth it?": a swerve base with continuous width and per-corner height, map-driven, with a dynamic Nav2 footprint and a measured cost/benefit.
   - Baselines: fixed wide, fixed narrow, reactive IMU control, static optimisation (Iagnemma et al. 2003).
   - Closest work: Reid et al., JFR 2020 (MAMMOTH, footprint/height planning with energy cost); Wang et al., IEEE/ASME T-Mech 2026 (online track-width control, wheel-legged); Zhao et al., RA-L 2025 (ODD, spacing changed while driving). Kleinow et al. SPIE 2022 is a recorded talk only.
   - First analysis (11 Dec 2026, `~/swerve_metrics/research/rq1_analysis/RQ1_ANALYSIS.md`, static, literature μ): narrow is tip-limited at 18.7 / 16.3 / 14.2° safe side slope (lift 0 / 40 / 80 mm, 10° reserve). Past a μ-dependent track (436 mm asphalt, 348 mm packed dirt, 262 mm grass) the wheels slide before the robot tips, so the wide setting (692 mm) never raises the side-slope limit. Widening narrow → mid costs about 10 J (about 0.36 m of driving). So the question narrows to "how narrow can the robot safely be on this surface?", and the controller needs a μ estimate (planned: `/perception/mu_ahead` from the vision work).
2. **Traction-vector extraction from geometric wheel traps.** Novelty: strongest, in this narrower form.
   - Already published: lifting/unloading one corner while driving the others (NASA RP15 / Mini Rover, Shrivastava et al. 2020; MARCEL, Bouton & Gao JFR 2023; ERNEST, Bouton et al. 2026; VIPER's inchworm and wheel-walking modes), and a learned escape policy with an entrapment detector (Promit et al., arXiv 2610.24827, sim only).
   - New (no prior work found): (1) steering the three free wheels so their combined pull points out of the trap; (2) inching sideways with the telescopic width; (3) geometric traps on rigid ground (ditches, rock gaps), which Gazebo models truthfully; (4) trap detection with downward ToF plus spring droop and slip.
   - Baselines: naive reverse, symmetric push-pull/inching (Creager 2015; Moreland et al. 2011), wheel-walking, lift-only (MARCEL/RP15 style).
   - Grid: ditch depth 20–80 mm × width × friction × approach angle. Metrics: success, time, energy, peak tilt; detector time-to-detect and false alarms.
   - Target: IROS 2027 or RA-L with the IROS option (deadline 1 Mar 2027); early sim results fit an IROS/ICRA space- or field-robotics workshop.
3. **Anticipatory vs reactive vs end-to-end reconfiguration.** Novelty: crowded.
   - Perceptive vs blind is shown for legged robots (Miki et al., Sci. Robotics 2022); fair-comparison benchmarks exist for tracked flipper robots (Číhala et al. 2025, 2026), including a case where map-free beat map-based.
   - ERNEST (Bouton et al. 2026) has a look-ahead learned policy but fixed width/wheelbase and no hand-designed baseline.
   - Still open: a 2×2 study (reactive vs look-ahead × model-based vs learned) for width and height. Do it last, or fold a model-based-only version into the RQ1 paper.
4. **A sim-fidelity benchmark for a reconfigurable rover on real lidar terrain.**
   - Measure the Gazebo-vs-real gap in tilt, slip and tip margin as a function of width and height, and how much system identification plus randomisation closes it.
   - The 1:1 Yosemite lidar world is an asset here.
5. **Open-source engineering paper (JOSS or ROSCon talk):**
   - swerve ros2_control controller with module-flip optimisation;
   - elevation-map traversability layer for Nav2;
   - mimic-joint followers and the lift-actuator model for DART;
   - the two terrain suites and the A10 courses.

---

## Key references

All of these were found by searching the web on 10 Dec 2026. All were verified against arXiv or Crossref on 10 Dec 2026 (`~/swerve_metrics/research/LIT_CHECK.md`).

- Iagnemma, Rzepniewski, Dubowsky, Schenker, "Control of robotic vehicles with actively articulated suspensions in rough terrain," *Autonomous Robots* 14(1), 2003.
- Papadopoulos & Rey, "A new measure of tipover stability margin for mobile manipulators," ICRA 1996.
- Grand, Ben Amar, Plumet, Bidaud, "Stability and traction optimization of a reconfigurable wheel-legged robot," *IJRR* 23, 2004.
- Cordes, Kirchner, Babu, "Design and field testing of a rover with an actively articulated suspension system in a Mars analog terrain," *J. Field Robotics* 35, 2018 (SherpaTT).
- Creager et al., "Push–pull locomotion for vehicle extrication," *J. Terramechanics* 57, 2015.
- Moreland, Skonieczny, Asnani, Creager, Oravec, Wettergreen, "Inching locomotion for planetary rover mobility," IEEE Aerospace 2011.
- Shrivastava et al., "Material remodeling and unconventional gaits facilitate locomotion of a robophysical rover over granular terrain," *Science Robotics* 5(42), 2020.
- Kleinow et al., "Autonomous stabilization of a variable-geometry robotic platform," SPIE DCS 2022, presentation only (PC12124), doi:10.1117/12.2620768.
- Bouton et al., "Learning all-terrain locomotion for a planetary rover with actively articulated suspension," arXiv 2606.06790, 2026.
- Lee, Bjelonic, Reske, Wellhausen, Miki, Hutter, "Learning robust autonomous navigation and locomotion for wheeled-legged robots," *Science Robotics* 9(89), 2024.
- Xu, Pan, Xiao, "Reinforcement learning for wheeled mobility on vertically challenging terrain," arXiv 2409.02383 (VW-Chrono).
- Frey et al., "Fast traversability estimation for Wild Visual Navigation," RSS 2023, arXiv 2305.08510.
- Miki et al., "Elevation mapping for locomotion and navigation using GPU," IROS 2022, arXiv 2204.12876.
- Macenski et al., "Open-source, cost-aware kinematically feasible planning for mobile and surface robotics," IEEE Robotics and Automation Practice 2026, doi:10.1109/RAP.2026.3684018 (Smac; arXiv 2401.13078).
- Ishigami et al., "Terramechanics-based model for steering maneuver of planetary exploration rovers on loose soil," *J. Field Robotics* 24(3), 2007.
- Zhang, Dai, Hu, Negrut, "Using high-fidelity discrete element simulation to calibrate an expeditious terramechanics model…," arXiv 2407.18903 (Chrono SCM calibration).
- Kern et al., "Data-driven terramechanics approach towards a realistic real-time simulator for lunar rovers," iSpaRo 2025, pp. 662–668 (arXiv 2601.04547).
- Bjelonic, Tischhauser, Hutter, "Towards bridging the gap: systematic sim-to-real transfer for diverse legged robots," IJRR 2026, doi:10.1177/02783649261459628 (arXiv 2509.06342).
- Hwangbo et al., "Learning agile and dynamic motor skills for legged robots," *Science Robotics* 2019 (actuator networks).
- Kadian et al., "Sim2Real predictivity," RA-L 2020, arXiv 1912.06321.
- Meirion-Griffith & Spenko, small-wheel pressure–sinkage model, *J. Terramechanics* 2011
- Rudin et al., "Learning to walk in minutes…," CoRL 2021, PMLR 164:91–100 (arXiv 2109.11978)
- Wong, *Theory of Ground Vehicles*, 4th ed., 2008
