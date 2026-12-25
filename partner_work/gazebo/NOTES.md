# Gazebo tests

Gazebo Sim 10 (DART, 1 ms steps), one robot per process, using the project's own expanded URDF: same joints, masses, contacts and springs. Random per robot: grip,
start distance and angle, sensor errors.

**Not included:** the ROS 2 stack, the motor and battery model, and payload changes. In the climbs the depth picture is calculated from the world shape, not rendered.

## Climbing with the rover's own sensors (`batch.sh`, results in `runs/`)

| Test | Lift travel | Really on top | Time | Highest tilt |
|---|---|---|---|---|
| 40 mm kerb | 80 mm (today) | 10 of 10 | 158 to 167 s | 17 deg |
| two 40 mm steps | 80 mm (today) | 4 of 4 | 314 to 323 s | 18 deg |
| 80 mm kerb | 160 mm | 8 of 8 | 121 to 142 s | 25 deg |
| 40 mm kerb, just driving straight at it | 80 mm (today) | 0 of 5 | stopped at the kerb | |

The code is the same `../sensor_climb/climb_core.py` as in MuJoCo, with no changes for Gazebo.

## Kerb finder on rendered pictures (`run_camera.sh`, results in `runs_camera/`)

Gazebo rendered 48 depth pictures (12 per height) from 0.7 to 1.4 m away, up to 15 degrees off square. No screen is needed.

| Kerb | Found | Mean distance error | Mean height error |
|---|---|---|---|
| 40 mm | 12 of 12 | 8 mm | 0.7 mm |
| 80 mm | 12 of 12 | 15 mm | 0.6 mm |
| 100 mm | 12 of 12 | 26 mm | 1.5 mm |
| 150 mm | 12 of 12 | 20 mm | 7.6 mm |

From far away the distance always reads a little short, because the picture is thinned to 72 x 54 points. The calculated pictures give the same error at 80 mm, so they are a fair
stand-in. During a climb the rover keeps measuring as it gets closer, and the error drops to about 3 mm.

## Broken wheel and grip (`batch_fault_grip.sh`, results in `runs_fault_grip/`)

**Broken wheel:** 4 robots per case (one per wheel), slopes of 0, 8 and 14 degrees, goal 3 m ahead.
- The right wheel and fault type were found in 44 of 48 runs, about 0.6 s after the fault (longest 0.8 s). False alarms: 0 of 24 runs without a fault.
- Reached the goal: 22 of 24 with the shape change, 22 of 24 driving as normal. So Gazebo confirms the detection, but not the benefit of the shape change. A likely reason is
  that the motors here are not limited by a battery and motor model, so the other three wheels can drag a jammed wheel along. MuJoCo has that model.

**Grip:** 16 robots with a true grip of 0.2 to 1.0, using the formula fitted in MuJoCo without changes. Mean error 0.03, worst 0.12.
- The rover moved about 7 cm during the test (6 mm in MuJoCo), because it keeps pushing after the slip. It should stop at the first slip.
- On the 3 grippiest floors nothing slipped before the motor limit, so the answer there is only "at least this much".
