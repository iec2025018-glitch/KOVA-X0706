# Status

**Kerb results assume a fork without its side plate.** With the CAD plate solid (13 mm above ground) the 40 mm climb got 0 of 6 in Gazebo and 35 of 40 in MuJoCo. The real part must be measured.

| Item | Status | Branch | Result |
|---|---|---|---|
| 1. Tilt limit 28 deg | done; `mt_tilt28` evaluated, second seed training | partner/tilt28 | side slopes lose 6-11 points; `mt_tilt28` averages 52 %, scripted 48 %, `mt` 33 % |
| 2. Motor datasheets | done | partner/motor_datasheets | matches the maker's sheet; 3.5 A continuous is 2.5 x the rating |
| 3. Kerb curriculum | done | partner/kerb_curriculum | both CPU policies trained to 60 mm |
| 4. 80 mm kerb | done | partner/kerb80 | 0 of 100 at 50 to 80 mm for the scripted controller and both CPU policies |
| Future paper ideas | written | partner/future_papers | 6 problem statements |
| Kerb climb, one wheel at a time | works in MuJoCo with the rover's own sensors | partner/kerb_climb | 40 mm: 90 of 100; two 40 mm steps: 37 of 40; 80 mm with 160 mm lifts: 84 of 100; no false "I am up" in 280 climbs |
| Gazebo tests | done, without the ROS 2 stack | partner/gazebo_tests | 40 mm: 20 of 20; 80 mm with 160 mm lifts: 11 of 12; broken wheel found in 48 of 48 runs |
| Broken wheel and grip | works in MuJoCo and Gazebo | partner/faults_and_grip | jammed wheel at 8 deg: 36 of 60 reach the goal instead of 14; grip error 0.07 |
| Longer lift, CAD | concept | partner/long_lift_cad | 160 mm of travel fits under the arm |
| Body size search | done | partner/body_design | no gain from new wheel sizes or wheelbase; the longer lift is what helps |
| Gazebo with live camera, motor and battery limits | done | partner/gazebo_real | 40 mm: 12 of 12; 80 mm with 160 mm lifts: 7 of 12 |
| ROS 2 node for the climb | tested with a simulated rover, not in the full stack | partner/ros2_climb | 40 mm: 18 of 22 through its code; 5 of 5 full ROS climbs |
| Which controller for which situation | settings ready | partner/skill_switch | stuck wheel 3 to 100 of 100, ditch 1 to 90 of 100, by using the GPU policy there |
| Why `mt` passes kerbs in Gazebo | done | partner/mt_kerb_gap | different test setup; at 60 mm most passes go around the kerb |

Not done: house stairs, the full ROS 2 stack, the real robot.
