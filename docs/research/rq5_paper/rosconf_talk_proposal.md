# ROSCon talk proposal (draft 1, 11 Dec 2026)

<!-- Speaker: AUTHOR NAME, affiliation (placeholder). Format: regular talk, 20 min including questions.
ROSCon's call for proposals usually opens around May-June (LIT_CHECK.md, venues table); check the year's CfP for the
word limit and the fields it asks for. All numbers come from the same files as paper.md (see its source comments). -->

## Title

Gates before autonomy: measuring what a Gazebo model of a shape-changing swerve rover gets wrong

## Abstract (about 300 words)

Masqiller is a 15 kg four-wheel swerve rover that can change shape. It can
widen or narrow its track from 0.24 to 0.69 m, raise each corner by up to 80 mm
with lead-screw lifts, and it rides on sprung four-bar suspension. We built its
simulation in ROS 2 Lyrical and Gazebo Sim 10 (DART). Before writing any
autonomy, we required every model to pass a numeric gate: joints within 2 mm of
the CAD, tip angles within 2° of an analytic model, results changing less than
5 % when the time step is halved, and so on.

The gates found problems that a visual check missed:

- With the ODE collision detector, wheels sank up to 39 mm into a heightmap.
  Switching to Bullet reduced this to 4 mm at no cost in speed.
- DART's joint effort reports static loads in full but only about half of
  inertial loads. A correction factor fitted to acceleration data doubled every
  slope load, so the motor model stalled on a 5° board.
- Gazebo's IMU orientation is exact even with noise enabled, so an EKF or
  levelling loop that reads it sees an attitude no real IMU provides.
- WheelSlip silently reset wheel friction to 1.0, and DART's joint limits
  overrode the position servos of the lifts.

For each problem the talk shows how we detected it, the fix, and the
measurement that confirmed the fix. We also show the reusable parts: a 1:1
Yosemite world generated from public lidar, the RoboTerrain worlds ported to
Gazebo Sim 10, ten validation courses specified for both simulation and a
plywood build, a force-angle tip-over guard, and a `ros2_control` plugin with a
mock mode.

We also report what does not work yet. The real-time factor while driving is
0.35–0.63 against a 0.9 target, Nav2 reached 6 of 10 goals, and there is no real-robot
data yet. Attendees leave with a list of Gazebo behaviours to test before
trusting a model.

<!-- word count of the abstract: see SUBMISSION_CHECKLIST.md. Sources: LOG 10-11 Dec (39.2 -> 4.2 mm; effort 0.128 N m,
0.43-0.54 inertial; WheelSlip; wind link); imu_complementary.py; ROADMAP A1-A4, A7; NAV nav4.txt; VC. -->

## Outline (20 minutes)

| Time | Part | Content |
|---|---|---|
| 0:00–2:00 | The robot | Degrees of freedom: width, four lifts, four steers, springs, and 19 coupled joints. Why reconfiguration makes sim fidelity harder (CoG and support polygon change with configuration). |
| 2:00–4:00 | Gates | Stage A gates A1–A10, each with a pass criterion and a status. Table of what passes and what fails today. |
| 4:00–11:00 | Seven Gazebo/DART pitfalls | For each one: what we saw, how we measured it, the fix, and the number after the fix. (1) No mimic constraints in DART, solved with position followers. (2) Limit/servo order froze the lifts, solved with a separate actuator node. (3) ODE vs Bullet heightmap contact. (4) Effort reporting and the motor-model scaling bug. (5) IMU orientation is ground truth, solved with a complementary filter. (6) WheelSlip friction override, solved with a parameter-registry push. (7) Link merging and the wind test that applied no force. |
| 11:00–14:00 | Terrain and courses | Yosemite 1:1 pipeline (3DEP + NAIP, collision within 2 cm of the lidar); RoboTerrain port; the ten A10 courses and the shared sim/real command-profile and logging format. |
| 14:00–16:00 | Safety and posture | Force-angle guard (the flip replay now ends upright at 31°); the corner leveller (11.2° to 1.2° pitch on an 11° slope). |
| 16:00–17:00 | Honest status | Real-time factor, uncalibrated parameters, Nav2 6/10, rigid ground, no real-robot data yet. |
| 17:00–20:00 | Questions | |

## Notes for the reviewers' form

- **Audience:** ROS 2 users who simulate custom or field robots in Gazebo Sim, `ros2_control` users, and Nav2 users with holonomic bases.
- **What is new for ROSCon:** a list of Gazebo Sim 10 / DART behaviours with measured magnitudes, plus a gate-based way of finding them, presented as lessons rather than a product.
- **Availability:** the code is in a private repository today. It must be public under an OSI licence before the talk (see SUBMISSION_CHECKLIST.md).
