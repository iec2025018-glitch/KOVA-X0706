---
title: 'masqiller-sim: a ROS 2 and Gazebo simulation of a reconfigurable four-wheel swerve rover, with terrain suites, validation courses and numeric fidelity gates'
tags:
  - ROS 2
  - Gazebo
  - swerve drive
  - reconfigurable robots
  - field robotics
  - simulation fidelity
  - Python
  - C++
authors:
  - name: AUTHOR NAME
    orcid: 0000-0000-0000-0000
    affiliation: 1
affiliations:
  - name: AFFILIATION
    index: 1
date: 11 December 2026
bibliography: paper.bib
---

<!--
DRAFT 1 (11 Dec 2026). Every number below has its source file in an HTML comment (pandoc drops comments).
Abbreviations used in the comments:
  ROADMAP  = ros2_ws/src/swerve_sim_env/docs/ROADMAP.md (gate table, "Status (11 Dec 2026)")
  LOG      = swerve_metrics/PROGRESS_LOG.md (entries of 10 and 11 Dec 2026)
  REPORT   = swerve_metrics/masqiller_tests/REPORT.md
  VC       = ros2_ws/src/swerve_sim_env/docs/VALIDATION_COURSES.md
  README   = ros2_ws/src/swerve_sim_env/README.md ; RT = README_roboterrain.md
  DESC     = ros2_ws/src/masqiller_description/README.md
  MM       = swerve_sim_env/config/masqiller_models/motor_model.yaml
  NAV      = swerve_metrics/masqiller_tests/nav/results/*.txt
TODO before submission: the repository (https://github.com/iec2025018-glitch/KOVA-X0706) is PRIVATE and has
no top-level LICENSE. JOSS requires a public repository under an OSI-approved licence. Make it public, add a
LICENSE (all package.xml files already declare Apache-2.0), and check the third-party licences in
swerve_sim_env/third_party/roboterrain/ (see SUBMISSION_CHECKLIST.md). The name "masqiller-sim" is a placeholder:
use the public repository name.
Word count (Summary to Limitations, comments excluded): see SUBMISSION_CHECKLIST.md; JOSS range 750-1750.
-->

# Summary

`masqiller-sim` is a set of ROS 2 packages that simulate *masqiller*, a 15 kg
four-wheel swerve rover that changes shape. Telescopic arms driven through a
belt cascade set its track width (0.236–0.692 m), a lead-screw lift at each
corner sets ride height (0–80 mm), and each wheel sits on a sprung four-bar
suspension. The packages provide the robot model, swerve drive and odometry,
posture and tip-over safety nodes, motor, battery, grip and sensor models, two
terrain suites, ten validation courses specified for both simulation and a real
build, a Nav2 configuration, and a `ros2_control` hardware interface with a mock
mode. They target ROS 2 Lyrical and Gazebo Sim 10 with DART physics
[@macenski2022ros2; @koenig2004gazebo; @lee2018dart].
<!-- mass 14.957 kg: DESC, ROADMAP A1. Track 0.476 + 2w, w in -0.120..+0.108: VC "Robot envelope". Lifts: DESC.
README: "ROS 2 Lyrical + Gazebo Sim 10 (Jetty)"; grip_presets.yaml: gz-physics 9, DART 6.16. -->

The software is organised around numeric *gates*: every model has a pass
criterion and a recorded status, and autonomy is not built on a model that
fails one. All results are from simulation; the physical robot has not yet been
run.
<!-- ROADMAP Stage A intro. LOG 11 Dec: physical lidar and cameras "come later (sim only for now)"; hardware plugin
"mock-tested" only. -->

# Statement of need

Simulation results need not predict real-world performance [@kadian2020].
Reconfigurable ground robots add to the problem: changing track width or body
height moves the centre of gravity and the support polygon, so tip-over margin,
wheel loads and traction all depend on the configuration [@papadopoulos1996;
@iagnemma2003; @reid2020].

The package is meant for researchers working on variable-geometry or
active-suspension ground robots in ROS 2 and Gazebo, and for anyone who needs a
Gazebo model whose fidelity limits are written down. It provides (1) a
reconfigurable swerve model that runs in DART, including coupled joints that
DART does not support directly; (2) realism models whose parameters are
labelled as datasheet values or placeholders, with bench procedures to replace
them; and (3) a reusable validation method: gates, sim/real courses, agreement
tolerances and the Sim2Real Correlation Coefficient [@kadian2020].
<!-- "uncalibrated: datasheet / placeholder": MM header; grip_presets.yaml "uncalibrated: literature";
procedures: tests/masqiller_tests/a5/BENCH_PROCEDURE.md, a6/FIELD_TESTS.md, a8/CAPTURE_PROCEDURE.md. -->

Terramechanics simulators address deformable soil, for example VW-Chrono
[@xu2024], DEM-calibrated soil models in Chrono [@zhang2024] and data-driven
lunar-rover simulation [@kern2025]. `masqiller-sim` does not replace them:
Gazebo ground is rigid, so the package limits its claims to geometric terrain
(slopes, steps, ditches, rock gaps) and says so in its documentation.
<!-- ROADMAP fact 3 "Gazebo has rigid ground ... Say this explicitly in any paper." -->

# Software

**Robot model and DART workarounds.** The URDF is generated from the CAD
(14.957 kg). The robot has 23 degrees of freedom (six of the free body, 13
actuated joints, four springs) and 19 mechanically coupled joints: ten belt-cascade stages, eight four-bar arm joints,
and the right width arm. The DART build used has no mimic constraints, so
`mimic_follower.py` keeps each coupled joint as a real joint under a position
controller commanded to *multiplier* × *measured master position* + *offset*.
All 18 follower joints move; cascade stages reach their end positions exactly,
with at most 4 mm lag while moving.
<!-- DESC; REPORT §8 (23 real / 24 sim DoF incl. 6 body DoF, 19 coupled); mimic_follower.py docstring; ROADMAP A2. -->
A second DART behaviour froze the ride-height lifts: DART applies the position
limit, then the velocity limit, then the servo, so under the body's weight the
lifts latched onto their limits. The fix moves the joint limits out of reach,
models the self-locking screw as 150 N of Coulomb friction, and applies the real
12 mm/s screw speed in `lift_actuator.py`. The lifts now raise the body 80 mm in
6.7 s.
<!-- REPORT §10; lift_actuator.py docstring; LOG 10 Dec problems table. -->

**Drive, odometry and posture.** `swerve_driver.py` computes swerve inverse
kinematics. Of the two equivalent module solutions, (angle, speed) and
(angle ± 180°, −speed), it picks the one inside the ±90° steering range that is
closest to the current angle. It ramps acceleration, slews steering at
2.7 rad/s, and while the width changes it adds each arm's sideways speed to that
wheel. Without this feed-forward, compressing the width while driving caused
14 cm of drift; with it, 0.2 cm. `swerve_odometry.py` solves the eight module
velocity equations for the body twist by least squares and inflates the
covariance with the residual.
<!-- swerve_driver.py and swerve_odometry.py docstrings; REPORT §4 item 1 (14 cm -> 0.2 cm; ROADMAP A2 says 0.3 cm). -->
`corner_leveler.py` uses the four lifts to balance diagonal wheel loads and
level the body. `stability_guard.py` computes a static force-angle tip margin
[@papadopoulos1996] per support edge from the IMU, width, lift and a CoG table.
Below 15° of margin it slows the robot and blocks narrowing and large steering
swings; below 5° it stops. Both nodes are off by default.
<!-- corner_leveler.py, stability_guard.py docstrings; warn_deg 15.0 in code; stop 5 deg: LOG 10 Dec; off by default:
LOG ("stability_guard:=true (off by default for now)"), REPORT §11b ("leveler itself stays off by default"). -->

**Realism models.** Each is a launch option with uncalibrated parameters:

- wheel motors (`motor_model.py`): DC gear-motor torque–speed line, current
  limit, winding heating, an L298N driver drop (1.9 V + 0.65 Ω·I) and a 3S LiPo
  pack with voltage sag and cut-off;
- grip (`surface:=`): nine friction and slip presets on Gazebo's WheelSlip
  system;
- sensors (`sensor_noise:=`): datasheet noise for the IMU, lidar, depth camera
  and time-of-flight (ToF) sensors, range-dependent depth noise, latency, and a
  cone-minimum ToF output like the real single-zone sensor;
- IMU processing: a complementary attitude filter and triple-IMU voting fusion;
- wind: a drag-equivalent side force, used in tests.

<!-- motor_model.py docstring; MM (driver_drop_v 1.9, driver_resistance_ohm 0.65, lipo, 3.3 V/cell cut-off); masq_grip.py,
grip_presets.yaml (default + 8); masq_sensor_noise.py, depth_noise.py, sensor_delay.py, tof_cone_min.py;
imu_complementary.py; imu_fusion.py; masqiller_tests/wind.py. LOG 10 Dec: measured noise within 1-3 % of config. -->

**Terrain and courses.** Suite A is a 1:1 model of 1.2 × 1.2 km of the Yosemite
Valley floor, generated by a script from USGS 3DEP 1 m lidar and NAIP imagery
[@usgs3dep]. Its collision mesh is within 2 cm of the lidar, and eight surface
classes carry friction and soft-soil parameters. Suite B ports four RoboTerrain
worlds [@roboterrain] from Gazebo Fortress to Gazebo Sim 10. Ten validation
courses (C0–C9: flat ground, slope ladder, side slopes, steps, two ditches,
narrow gaps, a low-friction patch, a stuck-wheel pit and a rock garden) are
generated into one world. The same document specifies their plywood build,
tolerances, logged topics, a command-profile format shared by sim and real, and
sim-versus-real agreement tolerances. A Rubicon segment (C9R) serves as a
sim-only regression course.
<!-- README Suite A (extent, pipeline, "within 2 cm of the lidar", 8 classes); RT; VC §2, §3, §5.2, §6, §7. -->

**Navigation and hardware.** `masqiller_navigation` configures
robot_localization [@moore2014], slam_toolbox [@macenski2021slam] and Nav2
[@macenski2020nav2] with the MPPI controller's omnidirectional motion model.
`masqiller_hardware` is a `ros2_control` system plugin with the same joints and
interfaces as the simulation, homing, E-stop, watchdogs, a CRC-checked serial
protocol and a mock mode. `masqiller_bringup` launches the stack for
simulation, mock or real hardware, and documents a step-by-step bring-up ladder.
<!-- nav2_params.yaml (MPPIController, motion_model "Omni"); ekf.yaml; masqiller_hardware/README.md;
masqiller_bringup/docs/BRINGUP_LADDER.md. -->

# Quality control and validation

Stage A of the roadmap defines gates A1–A10 (Table 1). Every test has a script,
raw logs and a written report in the repository. Unit tests cover the hardware
protocol and the traversability cost model; the IMU fusion node has a built-in
self-test; the hardware mock self-test passes 13/13 checks. There is no
continuous integration yet.
<!-- gtests: masqiller_hardware/test/test_protocol.cpp, masqiller_terrain_layer/test/, terrain_costmap/test/;
imu_fusion.py --selftest; LOG 10 Dec "13/13 self-tests pass"; no .github/ in ~/KOVA-X0706. -->

| Gate | Criterion (abridged) | Status, 11 Dec 2026 |
|---|---|---|
| A1 model = CAD | joints within 2 mm, mass within 1 % | pass |
| A2 every DoF works | each joint through its range under load | pass in sim |
| A3 numerics | < 5 % change when the step is halved | pass (1–3 %; spin 5.6 %) |
| A4 speed | real-time factor ≥ 0.9 flat, ≥ 0.7 rough | **fail**: 0.43–0.63 driving on flat, 0.35–0.37 on Rubicon |
| A5 motors | within 10 % of bench responses | model built; not calibrated |
| A6 contact | slip curves within 15 % of field tests | presets built; not calibrated |
| A7 stability | tip angle within 2° of analytic | pass in sim (≤ 0.6°, 18/18 cases) |
| A8 sensors | noise from real captures | datasheet noise only |
| A9 environment | battery, wind, temperature | partial; no temperature model |
| A10 courses | same courses in sim and real | sim world built; real build pending |

Table: Stage A gates. Sources: ROADMAP.md, PROGRESS_LOG.md.

<!-- ROADMAP gate table. A3: ROADMAP also lists jitter < 0.1 mm as a criterion but marks Pass with jitter 0-0.4 mm and
spin 5.6 % > 5 %: reported as ROADMAP states it; resolve before submission. A4: measured on a busy machine (load
13-26), values rough; flat driving: all sensors + full cascade 0.43 ... cascade off 0.63; Rubicon driving ODE 0.35,
Bullet 0.37. A7: ROADMAP "Pass in sim; real tilt board not started"; model includes spring compliance (rigid formula
off by up to 3.1 deg). A9: wind re-test valid, battery in A5, temperature not started. -->

Results that use these models:

- **Levelling:** on an 11° Rubicon slope the leveller reduces body pitch from
  11.2° to 1.2° and spring spread from 32.4 to 9.7 mm.
- **Tip-over guard:** a drive replay that had flipped the robot now ends
  upright; the guard stops at 31° nose-down and refuses the steering swing.
  Normal driving keeps 96–99 % speed tracking.
- **State estimation:** the EKF reduces the yaw error after two spins from
  10.3° (wheel odometry) to 0.15°.
- **Navigation:** Nav2 reported 6 of 10 goals reached on a flat test world, but
  only the first four ended within 10 cm of the goal. A 60 mm kerb is seen only
  by the short-range ToF sensors; the robot dithers and odometry drifts.

<!-- REPORT §11; LOG 10 Dec (guard); ROADMAP B1 + NAV loc5.txt (spin_2turns: /odom 10.266 deg, EKF 0.149 deg);
NAV nav4.txt (succeeded 6/10; goals 1-4 final_err 0.059-0.099 m; goals 6-7 "SUCCEEDED" with 0.82-1.0 m error). -->

The state-estimation and navigation results used the earlier 3D lidar with
sensor noise off; the sensor suite changed to a 2D lidar and three IMUs on
11 December 2026, and these tests have not been repeated.
<!-- ROADMAP Stage B note. -->

Three fidelity findings may help other Gazebo users:

1. **Collision detector on heightmaps.** With DART's ODE collision detector, the
   80 mm wheels sank up to 39.2 mm (mean 14.8 mm) into the 8-bit Rubicon
   heightmap; sphere wheels did no better (39.6 mm). With the Bullet detector
   the worst case was 4.2 mm (mean 0.6 mm), at the same real-time factor. The
   height reference was first checked with 81 dropped probes (median error
   +1.5 mm). The Yosemite worlds still use ODE and are not yet re-checked.
2. **Joint effort under-reports inertial load.** Under DART velocity servos,
   static wheel loads appear in full in the joint effort (0.128 N·m on a 5°
   board, exactly *mgr* sin 5°/4), but inertial loads appear at only 0.43–0.54
   of their value, and front and rear servos fight at about ±1.35 N·m. A
   global effort scale of 2.0 therefore doubled static loads, and the motor
   model stalled on 5°. The fix scales only the inertial term and uses the
   four-wheel mean. Afterwards the holdable slope agrees with
   asin(4τ~stall~/(*mgr*)): 4.2° for the vendor torque, and the robot stalls on
   the 5° board.
3. **IMU orientation is ground truth.** Gazebo's IMU orientation stays exact
   with noise enabled, because SDF has no orientation noise. The EKF therefore
   fuses only the gyro, and `imu_complementary.py` supplies the attitude a real
   IMU pipeline would produce.

<!-- (1) LOG 10 Dec wheel-sinking table, probe check, speed benchmark (Rubicon 0.37 vs 0.35); worlds/roboterrain/*.sdf
collision_detector bullet; yosemite*.sdf ode; REPORT §12 (8-bit 513x513 heightmap). (2) MM comments; LOG 11 Dec motor
bug and "Motor result after the fix" (vendor 0.108 N m -> 4.2 deg calc, sim stalls on 5 deg); ROADMAP A5.
(3) imu_complementary.py docstring; ROADMAP B1, A8. -->

**Limitations.** The real-time factor fails its gate. Motor, grip and sensor
parameters are not calibrated. Yosemite's soft-soil model was tuned for 150 mm
wheels and gives 58–69 % slip for these 80 mm wheels, unverified. The A10
course runner and metrics script are not yet written. No real-robot data
exist: running the A10 courses on the robot and reporting the Sim2Real
Correlation Coefficient is future work.
<!-- ROADMAP A4, A5, A6 (58-69 %; REPORT §2 gives 50-75 % for an earlier run); VC header ("course runner and metrics
script ... still to be written"); VC §6 step 8. -->

# Acknowledgements

<!-- TODO (authors): funding, institutional support, contributors, and any disclosure JOSS requires about
AI-assisted development (see SUBMISSION_CHECKLIST.md). -->
ACKNOWLEDGEMENTS PLACEHOLDER. RoboTerrain worlds: Jack Vice (Apache-2.0).
Inspection-site assets: Clearpath Robotics (BSD-3-Clause). Rubicon, Null Island
and Coast Water: Open Robotics; walking actor: Mingfei (Gazebo Fuel,
CC-BY-4.0). Elevation and imagery: USGS 3DEP and USDA NAIP (public domain).
Weather: ERA5 and ERA5-Land (Copernicus Climate Change Service) via Open-Meteo
(CC-BY-4.0).
<!-- third_party/roboterrain/NOTICE-Fuel-CC-BY-4.0.txt; README "Data credits"; RT "Licences". -->

# References
