# Status

| Item | Status | Branch | Result |
|---|---|---|---|
| 1. Tilt limit 28 deg | code and evals done; `mt_tilt28` training, not evaluated yet | partner/tilt28 | side slopes lose 6-11 points, the rest at most 1 |
| 2. Motor datasheets | done | partner/motor_datasheets | matches the maker's sheet; 3.5 A continuous is 2.5 x the rating |
| 3. Kerb curriculum | done | partner/kerb_curriculum | both CPU policies trained to 60 mm |
| 4. 80 mm kerb | done | partner/kerb80 | 0 of 100 at 50 to 80 mm for the scripted controller and both CPU policies |
| Future paper ideas | written | partner/future_papers | 6 problem statements |
| Kerb climb, one wheel at a time | works in MuJoCo with the rover's own sensors | partner/kerb_climb | 40 mm: 91 of 100; two 40 mm steps: 39 of 40; 80 mm with 160 mm lifts: 77 of 100 |
| Gazebo tests | done, without the ROS 2 stack | partner/gazebo_tests | 40 mm: 10 of 10; 80 mm with 160 mm lifts: 8 of 8; kerb found in 48 of 48 rendered pictures |
| Broken wheel and grip | works in MuJoCo and Gazebo | partner/faults_and_grip | jammed wheel at 8 deg: 36 of 60 reach the goal instead of 14; grip error 0.07 |
| Longer lift, CAD | concept | partner/long_lift_cad | 160 mm of travel fits under the arm |
| Body size search | done | partner/body_design | no gain from new wheel sizes or wheelbase; the longer lift is what helps |

Not done: house stairs, ROS 2 integration, real robot.
