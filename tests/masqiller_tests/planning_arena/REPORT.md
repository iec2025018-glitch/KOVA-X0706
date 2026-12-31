# Path planning test, 31 Dec 2026 (Nav2, no pre-built map)

## The planner
slam_toolbox builds a map live from the LiDAR. SmacPlanner2D (grid search) plans the route on a rolling 20 x 20 m
costmap. MPPI (samples many short trajectories, rectangle footprint) drives it. A terrain layer adds cost from the
depth camera. No neural network. No Yosemite map is stored: it plans in any new arena.

## Results (ideal IMU/pose defaults, one run each)
| Test (new arena, never tuned on) | Result |
|---|---|
| Goal 13 m away from start (run A, plus 2 more goals > 13 m) | Rejected at once, "goal outside map" (3/3) |
| 6 m goal, box dropped on the route while driving | Reached (0.05 m), went around, closest 0.26 m |
| Goals past boxes and a U-shaped trap (B, C, D) | Reached 6/6, errors 0.02-0.39 m. The U is visible to the LiDAR from outside |
| 0.62 m gap, resizing off (B; robot 0.72 m wide) | Failed: "no valid path" |
| 0.62 m gap, resizing on (C) | Failed: "no valid path", barely moved (width did change, -0.12 m seen during the goal) |
| 0.62 m gap, forced to 0.48 m first (D) | Drove 2 m to 0.6 m short of the wall, then "no valid path" |
| Maze from RoboTerrain, 4 goals (M) | 4/4 reached, errors 0.02-0.22 m, path up to 1.8 x straight line |

No footprint overlap seen in the arena (closest 0.10 m). Pose was sampled only about once a second; the maze had no
clearance measurement. The closed room with a 0.40 m opening was never reached (it is behind the 0.62 m gap), so
refusal of a too-narrow opening is NOT tested. Replan counts were not measured.

## Which earlier tests used the planner
- Reconfiguration course, risk suite, Yosemite combined and meadow runs: NO. mission_bt backend 'follow' drives
  scripted waypoints.
- Nav2 was used on 12 Dec: maze 7/10 (ideal), 8/10 (motor model); Yosemite road gate 7/7. Older stack.

## Gaps found
1. Goals beyond about 10 m fail. Needs a larger global costmap or sending intermediate points.
2. Planner and resizing are not coordinated: the planner does not know the robot can narrow, and narrowing alone was
   not enough for a 0.62 m gap. Likely cause (not proven): inflation plus map error closes the remaining margin.
3. No exploring: it needs a goal point. No saving/reloading a map is set up.
4. LiDAR scan uses a height band from 0.30 m: lower objects are left to the front depth camera only.
5. Not tested: sensor noise, moving people, glass/water, slopes in this round, object recognition feeding the planner.
   On 12 Dec walking actors and localisation drift (0.3-0.9 m) caused failures.

## Run problems (not navigation results)
One run did not start (no base_footprint transform); one maze run was mixed with another job's sim on ROS domain 61.
Both rerun. Files kept: results/*nav_not_up*, *invalid*.
