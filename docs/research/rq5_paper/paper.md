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
DRAFT 1 (11 Dec 2026). Every number below has its source file in an HTML comment.
Abbreviations used in the comments:
  ROADMAP  = ros2_ws/src/swerve_sim_env/docs/ROADMAP.md (gate table, status 10 Dec 2026)
  LOG      = swerve_metrics/PROGRESS_LOG.md (entries of 10 and 11 Dec 2026)
  REPORT   = swerve_metrics/masqiller_tests/REPORT.md
  VC       = ros2_ws/src/swerve_sim_env/docs/VALIDATION_COURSES.md
  README   = ros2_ws/src/swerve_sim_env/README.md ; RT = README_roboterrain.md
  DESC     = ros2_ws/src/masqiller_description/README.md
  MM       = swerve_sim_env/config/masqiller_models/motor_model.yaml
  NAV      = swerve_metrics/masqiller_tests/nav/results/*.txt
TODO before submission: the repository (https://github.com/iec2025018-glitch/KOVA-X0706) is PRIVATE and has
no top-level LICENSE. JOSS requires a public repository under an OSI-approved licence. Make it public, add a
LICENSE (package.xml files already declare Apache-2.0), and check the third-party licences in
swerve_sim_env/third_party/roboterrain/ (see SUBMISSION_CHECKLIST.md). Replace the repository name/URL below
once the public name is fixed.
-->

# Summary

`masqiller-sim` is a set of ROS 2 packages that simulate *masqiller*, a 15 kg
four-wheel swerve rover whose shape can change: its track width is set by
telescopic arms driven through a belt cascade, each corner has a lead-screw lift
for ride height, and each wheel sits on a sprung four-bar suspension.
<!-- mass 14.957 kg: DESC; ROADMAP A1. Width +108/-120 mm per side, lifts 0-80 mm: DESC joint table. -->
The packages provide the robot model, a swerve drive and odometry stack, posture
and tip-over safety nodes, actuator, battery, grip and sensor models, two terrain
suites, ten validation courses that are specified for both simulation and a real
build, a Nav2 configuration, and a `ros2_control` hardware interface with a mock
mode. They target ROS 2 Lyrical and Gazebo Sim 10 with the DART physics engine
[@macenski2022ros2; @koenig2004gazebo; @lee2018dart].
<!-- README: "ROS 2 Lyrical + Gazebo Sim 10 (Jetty)"; grip_presets.yaml: gz-physics 9, DART 6.16. -->

The software is organised around numeric *gates*: each model has a pass
criterion and a recorded status, and autonomy work is not built on a model that
fails one. The paper reports which gates pass, which fail, and several Gazebo and
DART behaviours that silently distorted results until they were measured. All
results are from simulation; the physical robot has not yet been run.
<!-- ROADMAP Stage A intro: "Do not build autonomy on a sim that fails one". LOG 11 Dec: "the physical lidar and
cameras come later (sim only for now)"; hardware plugin "mock-tested" only. -->

# Statement of need

Simulation results need not predict real-world performance [@kadian2020], and
the gap is hard to see from inside a simulator. Reconfigurable ground robots
make this harder: changing track width or body height moves the centre of
gravity and the support polygon, so tip-over margins, wheel loads and traction
all depend on the configuration [@papadopoulos1996; @iagnemma2003; @reid2020].

This package is meant for researchers who study variable-geometry or
active-suspension ground robots in the ROS 2 and Gazebo toolchain, and for
anyone who needs a Gazebo model whose fidelity limits are written down. It
provides three things in one place: (1) a mechanically detailed reconfigurable
swerve model that runs in DART, including the coupled joints that URDF and DART
do not support directly; (2) realism models whose parameters are labelled as
datasheet values or placeholders, with bench procedures to replace them; and
(3) a validation method (gates, courses, tolerances, and the Sim2Real
Correlation Coefficient of @kadian2020) that can be reused for other robots.
<!-- "uncalibrated: datasheet / placeholder" labels: MM header; grip_presets.yaml "uncalibrated: literature";
bench procedures: tests/masqiller_tests/a5/BENCH_PROCEDURE.md, a6/FIELD_TESTS.md, a8/CAPTURE_PROCEDURE.md. -->

Terramechanics-oriented simulators address deformable soil, for example
VW-Chrono [@xu2024], DEM-calibrated soil contact models in Chrono [@zhang2024]
and data-driven real-time lunar-rover simulation [@kern2025]. `masqiller-sim`
does not replace them. Gazebo ground is rigid, so the package limits its claims
to geometric terrain (steps, ditches, rock gaps, slopes) and states this
limitation in its documentation.
<!-- ROADMAP fact 3 "Gazebo has rigid ground ... Say this explicitly in any paper." -->

# Software

**Robot model and DART workarounds.** The URDF is generated from the CAD
(14.957 kg) and has 49 joints. The real robot has 23 degrees of freedom, and 19
more joints are mechanically coupled: ten belt-cascade stages, eight four-bar
arm joints, and the right width arm, which follows the left.
<!-- DESC; URDF joint count 49 (grep); REPORT §8: 23 real / 24 sim, 19 coupled. -->
The DART build used has no mimic constraints. `mimic_follower.py` therefore keeps
each coupled joint as a real joint under a position controller, which it
commands to *multiplier* × *measured master position* + *offset*. All 18
follower joints move; cascade stages reach their exact end positions with at
most 4 mm lag while moving.
<!-- swerve_sim_env/scripts/roboterrain/mimic_follower.py docstring; ROADMAP A2; REPORT §1. -->
A second DART behaviour froze the ride-height lifts. DART applies the position
limit, then the velocity limit, then the servo. Under the body's weight the lift
joints latched onto their limits and crept down at the 12 mm/s limit speed.
The fix moves the joint limits out of reach, models the self-locking screw with
150 N of Coulomb friction, and applies the real 12 mm/s speed in a separate
node (`lift_actuator.py`). The lifts now raise the body from 0 to 80 mm in 6.7 s.
<!-- REPORT §10; lift_actuator.py docstring; LOG 10 Dec problems table. -->

**Drive, odometry and posture.** `swerve_driver.py` performs swerve inverse
kinematics. For each module it picks, of the two equivalent solutions (angle,
speed) and (angle ± 180°, −speed), the one inside the ±90° steering range and
closest to the current angle. It ramps acceleration and slews steering at
2.7 rad/s. It also adds each arm's sideways speed to that wheel while the width
changes. Without this feed-forward, compressing the width while driving gave
14 cm of drift; with it, 0.2 cm.
<!-- swerve_driver.py docstring; REPORT §4 items 1-2 (14 cm -> 0.2 cm; Rubicon sprint tilt 34 -> 14 deg). -->
`swerve_odometry.py` solves the eight module-velocity equations for the three
body velocities by least squares and uses the residual to inflate the
covariance. `corner_leveler.py` uses the four lifts to balance diagonal wheel
loads and level the body. `stability_guard.py` computes a static force-angle
tip margin [@papadopoulos1996] per support edge from the IMU, the width, the
lift and a CoG table. Below 15° of margin it slows the robot and blocks
narrowing and large steering swings; below 5° it stops the robot. Both nodes are
off by default.
<!-- swerve_odometry.py, corner_leveler.py, stability_guard.py docstrings; warn_deg 15.0 in code; stop 5 deg: LOG 10 Dec;
off by default: LOG "stability_guard:=true (off by default for now)", REPORT §11b "leveler itself stays off by default". -->

**Realism models (launch options).** These models are optional, selected by
launch arguments, and use uncalibrated parameters until bench data exist.

- Wheel motors (`motor_model.py`): a DC gear-motor model with a torque–speed
  line, current limit and winding heating. It includes an L298N driver drop
  (1.9 V + 0.65 Ω·I) and a 3S LiPo pack with sag and a cut-off.
- Grip (`surface:=`): nine per-surface friction and slip presets, built on
  Gazebo's WheelSlip system.
- Sensor noise (`sensor_noise:=`): datasheet noise for the IMU, lidar, depth
  camera and time-of-flight (ToF) sensors, a range-dependent depth-noise node, a
  latency relay, and a cone-minimum ToF output that matches the real
  single-zone sensor.
- IMU attitude: a complementary attitude filter and a triple-IMU voting fusion
  node.
- Wind: a side load applied as a drag-equivalent wrench in tests.

<!-- motor_model.py docstring, MM (driver_drop_v 1.9, driver_resistance_ohm 0.65, lipo, cutoff 3.3 V/cell);
masq_grip.py, grip_presets.yaml (default + 8 presets; LOG 10 Dec "A6 ground grip done"); masq_sensor_noise.py,
depth_noise.py, sensor_delay.py, tof_cone_min.py docstrings; imu_complementary.py; imu_fusion.py;
masqiller_tests/wind.py. LOG 10 Dec: measured sensor noise within 1-3 % of the configured values. -->

**Terrain and courses.** Suite A is a 1:1 model of 1.2 × 1.2 km of the
Yosemite Valley floor. It is built from USGS 3DEP 1 m lidar and NAIP imagery
[@usgs3dep] by a script that downloads, classifies and meshes the data. The
collision mesh is within 2 cm of the lidar, and eight surface classes carry
friction and soft-soil parameters.
<!-- README Suite A: extent table, data pipeline, "within 2 cm of the lidar", surface physics table (8 classes). -->
Suite B ports four RoboTerrain worlds [@roboterrain] from Gazebo Fortress to
Gazebo Sim 10. Ten validation courses, C0–C9, are generated into one world:

- flat ground;
- a 5–25° slope ladder and 10–20° side slopes;
- 30–75 mm steps;
- a ditch to cross and a ditch to escape from;
- 450–560 mm gaps;
- a low-friction patch;
- a stuck-wheel pit;
- a rock garden.

For each course the same document gives the real plywood build, its
tolerances, the logged topics, a shared command-profile format and the
agreement tolerances between simulation and real runs. A further course, C9R,
is a Rubicon regression segment that exists only in simulation.
<!-- RT; VC §2, §3, §5.2, §6, §7. -->

**Navigation and hardware.** `masqiller_navigation` configures
robot_localization [@moore2014], slam_toolbox [@macenski2021slam] and Nav2
[@macenski2020nav2] with the MPPI controller in its omnidirectional motion
model. `masqiller_hardware` is a `ros2_control` system plugin with the same
joints and command interfaces as the simulation. It handles homing, E-stop,
watchdogs and a serial protocol with CRC, and it has a mock mode for testing
without boards. `masqiller_bringup` starts the same stack for simulation, mock or
real hardware, and documents a step-by-step bring-up ladder.
<!-- nav2_params.yaml (MPPIController, motion_model "Omni"); ekf.yaml; masqiller_hardware/README.md;
masqiller_bringup/docs/BRINGUP_LADDER.md. -->

# Quality control and validation

Stage A of the roadmap defines ten gates (A1–A10), each with a pass criterion.
Table 1 shows their status on 11 December 2026. Scripts, raw logs and a report
for every test are kept in the repository. Unit tests cover the hardware
protocol and the traversability cost model, and the IMU fusion node has a
built-in self-test. The mock self-test of the hardware layer passes 13 of 13
checks. No continuous integration is set up yet.
<!-- ament gtests: masqiller_hardware/test/test_protocol.cpp, masqiller_terrain_layer/test/, terrain_costmap/test/;
imu_fusion.py --selftest; LOG 10 Dec "13/13 self-tests pass"; no .github/ in the repo. -->

| Gate | Criterion (abridged) | Status |
|---|---|---|
| A1 model = CAD | joints within 2 mm, mass within 1 % | pass |
| A2 every DoF works | each joint moves through its range under load | pass in sim |
| A3 numerics | jitter < 0.1 mm; < 5 % change when the step is halved | pass (1–3 %; spin 5.6 %) |
| A4 speed | real-time factor ≥ 0.9 on flat ground, ≥ 0.7 on rough terrain | **fail**: 0.43–0.63 while driving on flat ground, 0.35–0.37 on Rubicon |
| A5 motors | step response within 10 % of the bench | model built; calibration not started |
| A6 contact | slip curves within 15 % of field tests | presets built; calibration not started |
| A7 stability | tip angle within 2° of the analytic value | pass in sim (within 0.6° in 18/18 cases) |
| A8 sensors | noise from real captures | datasheet noise; no real captures yet |
| A9 environment | battery, wind, temperature | partial: battery and wind; no temperature model |
| A10 courses | same courses in sim and real | defined, sim world built; not built for real |

Table: Status of the Stage A gates on 11 December 2026. Sources: ROADMAP.md and PROGRESS_LOG.md.

<!-- ROADMAP gate table "Status (11 Dec 2026)". A3: jitter 0-0.4 mm is marked Pass in ROADMAP although the stated
criterion is < 0.1 mm; reported as ROADMAP states it (reviewers may notice: fix the criterion or the verdict).
A4: ROADMAP A4 row, measured on a busy machine (load 13-26), values rough; flat world driving: all sensors + full
cascade 0.43 ... cascade off 0.63; Rubicon ODE 0.35, Bullet 0.37 while driving; "No configuration reaches 0.9 while
driving". A7: ROADMAP A7 "Pass in sim; real tilt board not started"; the analytic model includes spring compliance
(the rigid formula is off by up to 3.1 deg). A9: ROADMAP A9 (wind re-test valid; temperature not started). -->

The state-estimation and navigation results below were measured with the
earlier 3D-lidar configuration and with sensor noise off. On 11 December 2026
the sensor suite changed to a 2D lidar and three IMUs; these tests have not yet
been repeated with the new sensors.
<!-- ROADMAP Stage B note: "The Phase 2-6 results below were measured with the old L2 pipeline ... and sensor noise off." -->

Measured results that depend on the models above:

- **Levelling.** On an 11° Rubicon slope the corner leveller reduces body pitch
  from 11.2° to 1.2° and the spring spread from 32.4 to 9.7 mm.
- **Tip-over guard.** A drive replay that had flipped the robot now ends
  upright: the guard stops at 31° nose-down and refuses the steering swing.
  Normal driving is unchanged (96–99 % speed tracking).
- **State estimation.** The EKF reduces the yaw error after two spins from
  10.3° (wheel odometry) to 0.15°. This was measured with sensor noise off.
- **Navigation.** Nav2 reported 6 of 10 goals reached on a flat test world, but
  only the first four ended within 10 cm of the goal. A 60 mm kerb is seen only
  by the short-range ToF sensors, and the robot then dithers and its odometry
  drifts.

<!-- REPORT §11; LOG 10 Dec (guard); LOG 11 Dec + NAV loc5.txt (spin_2turns: /odom 10.266 deg, EKF 0.149 deg);
NAV nav4.txt (summary succeeded 6/10; goals 1-4 final_err 0.059-0.099 m, goals 6-7 "SUCCEEDED" with 0.82-1.0 m). -->

Three fidelity findings are likely to matter to other Gazebo users:

1. **Collision detector on heightmaps.** In DART with the ODE collision
   detector, the 80 mm wheels sank up to 39.2 mm (mean 14.8 mm) into the 8-bit
   Rubicon heightmap. Sphere wheels made no difference (39.6 mm). With the
   Bullet collision detector the worst case was 4.2 mm (mean 0.6 mm), at the
   same real-time factor (0.37 vs 0.35). The height reference was checked first
   with 81 dropped probes (median error +1.5 mm). The Yosemite worlds still use
   ODE and have not been re-checked.
2. **Joint effort under-reports inertial load.** Under DART velocity servos,
   static wheel loads appear in full in the joint effort. On a 5° board the
   mean wheel effort was 0.128 N·m, which equals *mgr* sin 5°/4. Inertial loads
   appear at only 0.43–0.54 of their value, and front and rear servos fight
   each other at about ±1.35 N·m. An early global effort scale of 2.0 doubled
   static loads, so the motor model stalled on 5°. The fix scales only the
   inertial term and averages the efforts over the four wheels. After the fix,
   the steepest slope the robot can hold agrees with
   asin(4τ~stall~/(*mgr*)). For the vendor torque this is 4.2°, and the robot
   stalls on the 5° board.
3. **IMU orientation is ground truth.** Gazebo's IMU orientation stays exact
   even with sensor noise enabled, because SDF has no orientation noise. The
   EKF therefore fuses only the gyro, and a complementary filter
   (`imu_complementary.py`) supplies the attitude a real IMU pipeline would
   produce.

<!-- (1) LOG 10 Dec wheel-sinking table, probe check, speed benchmark; worlds/roboterrain/*.sdf collision_detector
bullet; yosemite*.sdf ode; REPORT §12 (8-bit 513x513 heightmap). (2) MM comments; LOG 11 Dec motor bug + "Motor result
after the fix" table (vendor 0.108 N m -> 4.2 deg calc, 5 deg stall; eta 0.6: 8.5 deg calc, 5 deg success, 10 deg stall).
(3) imu_complementary.py docstring; LOG 11 Dec Phase 3 "Fuses the gyro only, because Gazebo's IMU orientation is
ground truth". -->

Smaller pitfalls are documented in the same way. The WheelSlip system replaces
the wheel friction with 1.0 unless the value is pushed through the parameter
registry. A wind force aimed at `base_link` had no effect, because the URDF to
SDF conversion merges that link into `base_footprint`.
<!-- masq_grip.py docstring; LOG 10 Dec problems table (wind). -->

**Limitations.** The real-time factor fails its gate. Motor, grip and sensor
parameters are not yet calibrated against measurements. Yosemite's soft-soil
model was tuned for 150 mm wheels and gives 58–69 % slip for these 80 mm wheels,
which has not been checked against real tests. The A10 course runner and
metrics script are not yet written. No real-robot data exist yet: running the
A10 courses on the physical robot and reporting the Sim2Real Correlation
Coefficient is future work.
<!-- ROADMAP A4, A5, A6 (58-69 % slip; REPORT §2 table gives 50-75 % for an earlier run); VC header "The course
runner and metrics script (§6) are still to be written"; VC §6 step 8. -->

# Acknowledgements

<!-- TODO (authors): funding, institutional support, contributors. -->
ACKNOWLEDGEMENTS PLACEHOLDER. The RoboTerrain worlds are by Jack Vice
(Apache-2.0). The inspection-site assets are by Clearpath Robotics
(BSD-3-Clause). The Rubicon, Null Island and Coast Water models are by Open
Robotics, and the walking actor is by Mingfei; these Gazebo Fuel assets are
under CC-BY-4.0. Elevation and imagery data come from USGS 3DEP and USDA NAIP
(public domain). Weather values come from ERA5 and ERA5-Land (Copernicus
Climate Change Service), accessed through Open-Meteo (CC-BY-4.0).
<!-- third_party/roboterrain/NOTICE-Fuel-CC-BY-4.0.txt; README "Data credits"; RT "Licences". -->

# References
