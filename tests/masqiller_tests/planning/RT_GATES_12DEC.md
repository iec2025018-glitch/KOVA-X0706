# RoboTerrain Nav2 gates: rt_maze, rt_inspection, rt_island (12 Dec)

Status: COMPLETE (12 Dec 09:35). Summary table and open items at the end.

## Setup

- Runner: `planning/run_rt.sh <tag> nav_test.py <maze|inspection|island|rubicon> [x y z yaw]` (new file; a copy of
  run.sh's logic with the RoboTerrain world table; run.sh / harness.sh untouched). World names from the SDFs:
  rt_maze `maze`, rt_inspection `inspect`, rt_island `moon`. Spawn defaults = swerve_sim_env
  `config/roboterrain/worlds.yaml`. Exports PLAN_DOMAIN=43, PART=plan3, GZ_IP=127.0.0.1,
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; writes `results/<tag>.cmd` (the full env of the run) next to `results/<tag>.txt`.
- Domain 43 / partition plan3 only, one sim at a time, through the shared sim_gate.sh (harness.sh).
- Fix needed to run outside domain 88 at all: `planning/common.py` asserted `ROS_DOMAIN_ID == '88'`, so every
  nav_test.py run with harness.sh `PLAN_DOMAIN` != 88 died at import (harness bug: PLAN_DOMAIN was added to
  harness.sh on 12 Dec but common.py was not updated). Now `assert DOM == os.environ.get('PLAN_DOMAIN', '88')` —
  identical behaviour when PLAN_DOMAIN is unset (88). Atomic replace (temp + chmod --reference + mv); backup
  `results/common.py.pre_rtgates`. Processes already running had loaded the old module (no effect on them).
- nav_test.py NOT changed. Mode per world (nav_test.py only uses MODE to pick the stack, nothing else is
  Rubicon-specific: the post/kerb clearance code runs only for MODE flat/edge):
  - rt_maze: `MODE=maze` -> the default (flat) stack: slam_toolbox map + static layer, /scan obstacle layer at full
    range, ToF layer, base nav2_params. Flat floor + 1 m tall walls = what that stack is for.
  - rt_inspection, rt_island: `MODE=rubicon` -> the rough-terrain stack of the Rubicon gate (make_rough_params.py:
    no SLAM, map = odom static TF, /scan only within 1.2 m, ToF layer off, collision monitor on tof_cliff only; the
    terrain_layer grades the D435i elevation map). The REPORT line says `"mode": "rubicon"`; that is the stack name.
- Ideal: `LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true"`, no NAV_ARGS (= the Rubicon
  reference gate gate_rubicon1_b4: base nav2_params, Smac 2D, base BT). GOAL_TIMEOUT=200 sim s, TEST_TIMEOUT=6000.
- Real motor: LAUNCH_EXTRA + `motor_model:=true motor_variant:=jgb37_520_12v_330rpm`; NAV_ARGS per world:
  - rt_maze: `motor_variant:=jgb37_520_12v_330rpm` (plain overlay). Why: the maze floor is flat (0 deg, a 0.5 m slab
    with its top at z = 0) and the walls are 1 m boxes, so no slope limit of either overlay can ever bind. The plain
    overlay keeps the ideal gate's planner (Smac 2D), BT and progress checker and only lowers the terrain_layer slope
    / uphill limits (non-binding here), so ideal vs 330 differ ONLY by the motor model -> a clean A/B of the motor on
    a turn-heavy course. The _planner overlay would additionally swap the planner (SlopeLatticePlanner), the BT
    (fail-fast 0.25 m / 8 s progress checker), the critics (slope critic + PathAngleCritic); none of that has any
    terrain to act on in a flat maze, so it would only confound the comparison.
  - rt_inspection, rt_island: `motor_variant:=jgb37_520_12v_330rpm_planner` (direction-aware switchback planner).
    Why: both have legs whose fall-line grade exceeds the motor's 2.0 (cruise) / 2.5 (climb at 0.1 m/s) deg uphill
    limit (inspection site 3-10 deg around the marker field; island shores 4-6 deg), where the plain overlay makes
    every uphill cell > 2.5 deg lethal for an isotropic Smac 2D plan (no switchbacks) — the failure mode the planner
    overlay was built to fix on Rubicon (slope_limits/README.md "planner (12 Dec)").

## How the goals were picked (all coordinates WORLD frame, m)

Tools (scratch, not part of the repo): the SDF collision geometry was read directly — maze: the 40 box links;
inspection / island: the COLLADA collision meshes (`inspection_world.dae`, `islandcollision.dae`, unit 0.01 m
applied) rasterised to 0.25 m height grids, plus the SDF box colliders (island pads / runway) and the 21 marker
poles (inspection). Reachability "in principle" = Dijkstra on that grid with the robot's limits: ideal = the base
terrain_layer limits (uphill <= 7.5 deg along the move, slope <= 15-20 deg, step <= 5-10 cm, 0.25 m footprint
dilation); motor = uphill <= 2.5 deg (climb @ 0.1 m/s), downhill <= 10.6 deg, 48 move directions (lattice reach 4, so
switchbacks count). Maze: clearance map (0.05 m) and 8-connected geodesic with clearance >= 0.40 m (robot 0.48 x
0.72 m, inscribed 0.26 m with padding). Legs were kept <= ~9 m straight-line because the global costmap is a 20 x 20 m
rolling window (a goal outside +-10 m of the robot cannot be planned to).

### rt_maze (spawn -2.0 0.0 0.25 yaw 1.5708 = worlds.yaml; free, clearance 1.38 m)
20 x 20 m arena, 36 boxes 1 m tall; flat floor (slab top z = 0).

| # | goal | leg: straight / geodesic m | goal clearance m | why |
|---|---|---|---|---|
| 1 | (-2.5, 4.5) | 4.5 / 4.7 | 1.47 | warm-up north in the open centre hall (smoke goal) |
| 2 | (-7.5, 7.5) | 5.8 / 6.2 | 2.47 | NW room through the 2 m corridor between wall10/wall11, two 90 deg turns |
| 3 | (-8.5, 2.0) | 5.6 / 9.9 | 1.48 | W hall: back out of the NW room, south, then west through the 2 m slot wall9/wall10 |
| 4 | (-9.5, -2.5) | 4.6 / 10.4 | 0.47 | 1 m wide, 3 m deep dead-end corridor (border wall / wall7), entered from its open south end |
| 5 | (-8.5, -8.5) | 6.1 / 9.0 | 1.47 | SW dead-end pocket behind a 1 m slot (wall1 / wall2) |
| 6 | (-1.0, -8.0) | 7.5 / 13.5 | 1.97 | S room: U-turn around the 6 m wall3, down the 2 m corridor x -3..-1 |
| 7 | (8.0, -2.0) | 10.8 / 14.6 | 1.97 | E room: back up the corridor, east along the 2 m band y -4..-2 |
| 8 | (9.0, 3.5) | 5.6 / 16.6 | 0.97 | NE strip: west round wall22, east through the 1 m slots between wall23 / wall31 / wall24 / wall32 / wall33 (zigzag) |
| 9 | (7.0, 8.0) | 4.9 / 14.1 | 0.98 | diagonal corridor between the two staircase walls (25-30 vs 31-36), towards its dead end |
| 10 | (2.0, 0.5) | 9.0 / 9.6 | 0.97 | back down the diagonal corridor to the centre |

### rt_inspection (spawn -19.5 -22.1 4.75 yaw 0.785 = worlds.yaml / upstream metrics spawn; ground z 4.52, 7.8 deg local slope)
Clearpath inspection site mesh (z 0-7.7 m, rolling 3-10 deg terrain with 1-2 m walls / platforms) + 21 marker poles
(0.1-0.3 m x 3 m). Goals = inspection stops ~0.8-1.1 m beside a marker pole (lowest-slope reachable spot around the
pole, >= 0.75 m from every pole), inside the upstream goal box x -27..-14, y -25..-18.

| # | goal | pole inspected | leg straight m | goal slope deg | z m | ideal / motor path m (grid model) |
|---|---|---|---|---|---|---|
| 1 | (-19.7, -19.8) | box4_blue5 | 2.3 | 0.8 | 4.43 | 2.3 / 2.3 |
| 2 | (-23.6, -20.6) | box7_blue7 | 4.0 | 8.0 | 4.57 | 4.1 / 6.9 |
| 3 | (-25.5, -22.5) | box8_green2 | 2.7 | 12.8 | 4.75 | 2.5 / 6.0 |
| 4 | (-21.1, -25.3) | box1_black | 5.2 | 6.6 | 4.89 | 6.5 / 29.2 (long switchback) |
| 5 | (-17.9, -26.4) | box5_red3 (crest) | 3.4 | 0.6 | 5.22 | 3.6 / 9.1 |
| 6 | (-13.9, -24.8) | box9_black2 | 4.3 | 3.9 | 5.00 | 4.3 / 4.3 |
| 7 | (-14.0, -22.5) | box3_blue | 2.3 | 8.2 | 4.79 | 2.5 / 2.5 |
| 8 | (-17.0, -20.0) | box4_blue | 3.9 | 5.0 | 4.53 | 3.9 / 3.9 |
| 9 | (-21.0, -20.3) | box10_black | 4.0 | 2.9 | 4.32 | 4.1 / 4.1 |
| 10 | (-22.6, -22.6) | box7_blue5 (inside the 4-pole cluster) | 2.8 | 3.2 | 4.47 | 4.9 / 7.9 |

### rt_island (spawn -6.2 -1.52 0.8 yaw 0 = worlds.yaml / upstream metrics spawn; ground z 0.52, 0.9 deg)
Null Island: collision mesh z -0.16..0.92 (interior < 2.5 deg, shores 3-6 deg down to the water at z ~ 0; the water is
visual only — no collision, so goals stay on land, z >= 0.2). Raised box pads (Collider01 at (-9.8, -8.3) 5 x 5 m,
top 0.626 = 0.10-0.13 m step: not climbable with 0.04 m wheels, below the 0.42 m scan plane, so only the D435i
terrain_layer can see it). Visual mesh = collision mesh to <= 3 cm at every goal (checked), so the camera sees the
physics surface. 3 walking actors (visual only, 1 m/s) circle the spawn area (triangles through (-2, 2), (-8.4, -1),
(-5.4, -4.4)).

| # | goal | leg straight m | z m | goal slope deg | ideal / motor path m | why |
|---|---|---|---|---|---|---|
| 1 | (-2.0, -1.0) | 4.2 | 0.61 | 1.1 | 4.6 / 4.6 | flat, through the actors' triangle (smoke goal) |
| 2 | (-5.5, -7.0) | 6.9 | 0.52 | 0.9 | 7.4 / 7.4 | flat, east of the raised pad |
| 3 | (-13.5, -9.0) | 8.2 | 0.52 | 1.0 | 12.2 / 12.2 | straight line crosses the 0.12 m raised pad -> detour |
| 4 | (-20.0, -13.0) | 7.6 | 0.35 | 2.5 | 8.2 / 8.2 | towards the SW shore |
| 5 | (-25.0, -20.0) | 8.6 | 0.20 | 5.1 | 9.1 / 9.1 | on the shore slope, 0.2 m above the water |
| 6 | (-18.0, -14.0) | 9.2 | 0.44 | 2.7 | 9.5 / 9.9 | climb back off the shore (motor: needs a diagonal) |
| 7 | (-13.0, -6.5) | 9.0 | 0.48 | 3.8 | 9.6 / 9.6 | inland, W of the pad |
| 8 | (-12.0, 2.0) | 8.6 | 0.56 | 0.9 | 8.9 / 8.9 | interior |
| 9 | (-19.0, 7.0) | 8.6 | 0.35 | 3.7 | 9.1 / 9.1 | down to the NW shore slope |
| 10 | (-11.0, 3.0) | 8.9 | 0.54 | 0.9 | 9.7 / 9.7 | climb back inland |

## Smoke runs
- smoke_rt_maze_ideal (goals 1-2): 2/2 SUCCEEDED, GT err 0.077 / 0.114 m, RTF 0.32-0.35. Spawn, SLAM, EKF, Nav2 OK.
- smoke_rt_inspection_ideal (goals 1-2, MODE=rubicon stack): **0/2**. G1 (2.3 m, 2 deg downhill) ABORTED 105 after
  188.7 s / 11 m of driving, robot ended 0.5 m from pole box10_black at (-21.07, -20.70); G2 ABORTED 104 (controller
  patience) without moving. Nav log: 638x "Soft reset triggered by trajectory validator", 271x "Path validation
  failed. Invalid pose indices: [0]" (the robot's own pose lethal), terrain_layer 119 lethal cells of 1175 at the
  start, 300-430 of ~2500 later. -> full gates held back, diagnosis run first (below).
- smoke_rt_island_ideal (goals 1-2): **1/2**. G1 (-2.0, -1.0) ABORTED 206 (GOAL_OCCUPIED) after 3.7 s: the planner
  found the goal cell lethal on a replan, and the Lyrical default BT does not run recoveries for 206 (aborts at once).
  The three walking actors cross this area every ~19 s (visual-only, but camera + lidar see them). G2 SUCCEEDED
  (GT err 0.138 m).

## Gate results

### rt_maze ideal (gate_rt_maze_ideal_g1, 04:26-05:14)

Command: `GOAL_TIMEOUT=200 TEST_TIMEOUT=6000 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" MODE=maze GOALS="-2.5,4.5;-7.5,7.5;-8.5,2.0;-9.5,-2.5;-8.5,-8.5;-1.0,-8.0;8.0,-2.0;9.0,3.5;7.0,8.0;2.0,0.5" ./run_rt.sh gate_rt_maze_ideal_g1 nav_test.py maze` (PLAN_DOMAIN=43 PART=plan3)

**gate_rt_maze_ideal_g1**: 7/10 valid succeeded, run valid=True, RTF 0.349-0.5, ctrl_hz_min 9.95
(rtf_settle 0.515; log_counts {'timed out': 156, 'is_path_valid': 152, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 3, 'Control loop missed': 11, 'Optimizer fail': 69, 'terrain_layer': 116, 'Failed to make progress': 56, 'Soft reset triggered': 669})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-2.5, 4.5] | SUCCEEDED  | 0.055 | 16.5 | 32.9 | 0.5 | 4.62 | [-2.501, 4.445, -0.0] | 0.07 | [-0.1, 0.4] | 0 | True |
| 2 | [-7.5, 7.5] | SUCCEEDED  | 0.083 | 17.9 | 36.8 | 0.486 | 5.97 | [-7.448, 7.435, -0.003] | 0.174 | [-0.5, 0.1] | 0 | True |
| 3 | [-8.5, 2.0] | SUCCEEDED  | 0.015 | 41.2 | 116.5 | 0.354 | 10.94 | [-8.515, 1.997, -0.0] | 0.411 | [0.0, 0.0] | 0 | True |
| 4 | [-9.5, -2.5] | CANCELED  | 0.049 | 202.0 | 556.3 | 0.363 | 11.87 | [-9.549, -2.499, 0.0] | 0.346 | [0.0, 0.0] | 0 | True |
| 5 | [-8.5, -8.5] | SUCCEEDED  | 0.077 | 107.6 | 295.5 | 0.364 | 10.38 | [-8.425, -8.483, -0.0] | 0.264 | [-0.0, 0.0] | 8 | True |
| 6 | [-1.0, -8.0] | SUCCEEDED  | 0.145 | 69.2 | 178.1 | 0.389 | 14.18 | [-0.917, -7.881, 0.0] | 0.359 | [0.1, -0.4] | 0 | True |
| 7 | [8.0, -2.0] | SUCCEEDED  | 0.265 | 71.4 | 159.2 | 0.448 | 18.98 | [7.801, -1.824, 0.0] | 0.945 | [0.0, 0.0] | 0 | True |
| 8 | [9.0, 3.5] | SUCCEEDED  | 0.281 | 193.6 | 424.5 | 0.456 | 36.29 | [8.782, 3.678, 0.0] | 0.898 | [0.1, 0.0] | 5 | True |
| 9 | [7.0, 8.0] | CANCELED 105 | 4.357 | 202.0 | 505.5 | 0.4 | 16.52 | [7.607, 3.686, 0.0] | 0.861 | [0.0, -0.0] | 7 | True |
| 10 | [2.0, 0.5] | ABORTED 105 | 2.723 | 156.2 | 448.2 | 0.349 | 4.72 | [4.53, 1.507, -0.0] | 0.815 | [0.0, 0.1] | 0 | True |

Failure analysis (nav log `logs/nav_gate_rt_maze_ideal_g1.log`):
- **G4 (-9.5, -2.5), 1 m dead-end corridor: CANCELED at the 200 s sim timeout although the robot was there (GT error
  0.049 m).** Nav2 never declared success: the goal heading is fixed by nav_test.py (+x of the start frame = world +y,
  along the corridor), which puts the robot's 0.72 m WIDE side across the 1.0 m corridor: 0.14 m per side minus 0.02
  m footprint padding. With the 5 cm costmap and the SLAM map ~0.1-0.3 m off truth, the footprint at the goal pose
  touches lethal cells: 41x "Path validation failed. Invalid pose indices: [0]" (the robot's own pose), 47x "Soft
  reset triggered by trajectory validator" (MPPI finds no collision-free rollout), 8x "Failed to make progress"
  while the map pose sat 0.08 m from the goal (xy_goal_tolerance 0.07). Cause: **controller / goal precision in a
  corridor only 0.28 m wider than the robot at the commanded heading** (a robot limit of this footprint + fixed goal
  yaw, not a harness bug). Physically the goal was reached.
- **G9 (7.0, 8.0): CANCELED, robot stuck at (7.6, 3.7); G10 (2.0, 0.5): ABORTED 105 at (4.53, 1.51).** Both legs start
  in the NE strip behind the 1 m zigzag slots (wall23 / wall24 / wall31-33). G8 got IN (193.6 of 200 s, 36 m of
  path for a 16.6 m route, 5 collision-monitor actions); getting back OUT failed: 245x trajectory-validator soft
  resets, 24x "Optimizer fail to compute path", 14x "Failed to make progress". Rotating a 0.48 x 0.72 m rectangle
  (0.87 m diagonal) through 1 m slot corners leaves ~0.07 m; MPPI's sampled rollouts nearly all hit the footprint
  check. G10 started from the stuck pose and only got as far as the 1 m slot between wall23 and wall31. Cause:
  **controller (MPPI) in 1 m slots with a 0.72 m wide footprint**; localisation made it worse — the SLAM pose was
  0.27-0.28 m off ground truth at G7/G8 (GT err of "SUCCEEDED" goals 0.265 / 0.281 m), which in a 1 m slot is half the
  margin. Not a harness bug.
- Localisation: EKF (odom) drift vs GT grew to 0.95 m over ~110 m (expected; Nav2 uses the SLAM map frame), SLAM
  pose error 0.27-0.28 m at the east goals. RTF 0.35-0.50 (2-3 sims on the machine), keep-up OK on every goal
  (ctrl 9.95-10 Hz), run valid.

### rt_maze real motor (gate_rt_maze_330_g1, 05:16-06:05)

Command: as the ideal gate + `LAUNCH_EXTRA="... motor_model:=true motor_variant:=jgb37_520_12v_330rpm" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm"` (plain overlay, see Setup).

**gate_rt_maze_330_g1**: 8/10 valid succeeded, run valid=True, RTF 0.333-0.491, ctrl_hz_min 9.98
(rtf_settle 0.466; log_counts {'timed out': 228, 'is_path_valid': 224, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 3, 'Control loop missed': 9, 'Optimizer fail': 19, 'terrain_layer': 106, 'Failed to make progress': 51, 'Soft reset triggered': 411})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-2.5, 4.5] | SUCCEEDED  | 0.076 | 16.5 | 33.6 | 0.491 | 4.58 | [-2.477, 4.428, -0.0] | 0.031 | [-0.1, 0.4] | 0 | True |
| 2 | [-7.5, 7.5] | SUCCEEDED  | 0.143 | 25.3 | 64.8 | 0.39 | 6.01 | [-7.377, 7.426, -0.001] | 0.217 | [-0.3, 0.1] | 0 | True |
| 3 | [-8.5, 2.0] | SUCCEEDED  | 0.06 | 47.5 | 137.5 | 0.345 | 10.35 | [-8.44, 1.993, 0.0] | 0.172 | [-0.1, -0.0] | 0 | True |
| 4 | [-9.5, -2.5] | ABORTED 105 | 0.015 | 190.5 | 566.7 | 0.336 | 12.33 | [-9.498, -2.515, 0.0] | 0.226 | [0.0, -0.0] | 0 | True |
| 5 | [-8.5, -8.5] | SUCCEEDED  | 0.043 | 137.1 | 411.6 | 0.333 | 10.4 | [-8.542, -8.508, 0.0] | 0.34 | [0.0, 0.0] | 8 | True |
| 6 | [-1.0, -8.0] | SUCCEEDED  | 0.014 | 74.0 | 217.2 | 0.341 | 14.32 | [-1.014, -8.002, 0.0] | 0.355 | [0.0, -0.5] | 1 | True |
| 7 | [8.0, -2.0] | SUCCEEDED  | 0.107 | 109.4 | 324.4 | 0.337 | 14.95 | [7.924, -2.075, 0.0] | 0.473 | [0.1, 0.1] | 1 | True |
| 8 | [9.0, 3.5] | CANCELED  | 2.852 | 202.0 | 604.1 | 0.334 | 33.02 | [6.344, 2.459, 0.0] | 0.463 | [0.0, -0.0] | 0 | True |
| 9 | [7.0, 8.0] | SUCCEEDED  | 0.127 | 146.9 | 417.5 | 0.352 | 11.74 | [6.939, 7.889, 0.0] | 0.46 | [0.0, 0.0] | 0 | True |
| 10 | [2.0, 0.5] | SUCCEEDED  | 0.048 | 27.7 | 80.0 | 0.346 | 9.43 | [2.014, 0.453, -0.0] | 0.388 | [-0.1, -0.2] | 0 | True |

Failure analysis:
- **G4 (-9.5, -2.5): ABORTED 105 with the robot 0.015 m from the goal (GT)** — same as the ideal gate: the goal heading
  puts the 0.72 m side across the 1.0 m corridor, Nav2's goal checker (0.07 m on the SLAM pose) is never satisfied,
  the progress checker aborts. Goal precision / controller in a too-narrow dead end, not the motor (it got there).
- **G8 (9.0, 3.5): CANCELED at 200 s, stuck at (6.34, 2.46)** in the 1 m slot between wall31 / wall32 / wall24 on the
  way into the NE strip (56x trajectory-validator soft resets, 33x "Path validation failed", 4x "Failed to make
  progress"). Same place as ideal G9/G10. The ideal robot squeezed in with 6 s to spare (193.6 / 200 s); with the
  motor model the slower manoeuvring (more stop/turn cycles) did not finish inside 200 s. Cause: controller (MPPI +
  0.72 m footprint in 1 m slots), the motor only adds time. Because the robot never entered the strip, G9 and G10
  started outside it and both succeeded (the ideal gate failed those two for exactly the inverse reason).
- Motor effect where both succeeded: G2 25.3 vs 17.9 s, G5 137.1 vs 107.6 s, G7 109.4 vs 71.4 s (slower start/stop
  and turning; flat floor, no stalls; motor_model logged no warnings). Precision was BETTER (GT err 0.014-0.143 m vs
  0.015-0.281 m; the SLAM pose error stayed <= 0.13 m this run).
- Summary maze: both configs fail only the two tightest features (1 m dead-end corridor at a fixed goal heading; the 1 m
  zigzag slots); ideal 7/10, motor 8/10. No harness/config bug found; nothing changed between the two runs.

## Diagnosis runs (12 Dec 06:20-, `planning/rt_diag.py`, run through run_rt.sh like nav_test.py)
`rt_diag.py` brings the stack up exactly as nav_test.py MODE=rubicon, snapshots /elevation_map/cells (all fields),
/global_costmap/costmap, /local_costmap/costmap and the ground-truth pose at the start and every 10 sim s while it
drives goal 1 (logs/diag_<tag>.npz). The cells were compared with the collision-mesh height grid and the
terrain_layer's lethal rules re-evaluated per cell (step >= 0.05 m, slope >= 22 deg, uphill robot->cell >= 7.5 deg).

### diag_rt_inspection (ideal config, goal 1 (-19.7, -19.8), 90 sim s)
- Perception is right: elevation-map height vs mesh, after the constant odom offset (-4.50 m = spawn height):
  median |error| 0.009-0.020 m; mapped slope median 7.4-8.0 deg, p90 10-12.7 deg (the site really is that steep).
- At the spawn (7.6 deg slope, roll -7.3 deg) 119 of the 615 cells within 1.5 m are already lethal, ALL from the
  uphill rule (robot->cell grade >= 7.5 deg), none from steps. The robot took the only open way, downhill (NW), into
  a hollow at (-20.8, -20.7), z 4.29-4.32 (mesh), 0.11 m below the goal 1.4 m away (5.7 deg mean grade, 7-10 deg
  facets on the rim). From then on 199-283 of ~900 cells within 1.5 m were lethal, again 100 % uphill-rule: every
  way out of a bowl is "uphill from the robot". It shuffled inside a 0.5 m patch for the rest of the run (GT track).
- Step-lethal cells (170-250) were all far away, at real 0.3-0.5 m steps (structures), slope-lethal at real > 22 deg.
- Verdict: **not a perception / harness bug — the configured uphill limit**. The base nav2_params terrain_layer
  (used by the "ideal" config too) marks any cell lethal whose grade along the robot->cell direction is >= 7.5 deg
  (comment in nav2_params.yaml: derived from the 330 rpm motor, "climbs only ~5-8 deg"). On the inspection site the
  typical facet grade is 7-10 deg, so the robot-relative rule boxes the robot in as soon as it stands in any dip
  (local-minimum trap: the rule is evaluated from the CURRENT pose, radially, not along the path). Not changed:
  it is a deliberate capability limit of the configuration under test (no loosening of limits).

### diag_rt_island (ideal config, goal 1 (-2.0, -1.0))
- Goal 1 SUCCEEDED this time (status 4, ~15 sim s) — the smoke-run GOAL_OCCUPIED (206) is not reproducible.
- At the start snapshot 580 cells were lethal, 480 by the STEP rule, at places where the mesh has NO step (true 3x3
  step at those cells 0.007 m; mapped step p90 0.26 m, slope p90 27.9 deg): the three walking actors around the spawn
  seen by the D435i as 1.8 m tall "objects". 10 s later 3 lethal cells were left (the mapper replaces a cell when it
  re-sees the ground there). Perception of the static island is exact (median |z error| 0.003-0.006 m).
- Verdict for smoke G1: a **dynamic obstacle (actor) in the global costmap at/near the goal** at the moment of a replan
  -> planner GOAL_OCCUPIED -> the Lyrical default BT does not run recoveries for 206 and aborts at once. World
  dynamics + Nav2 BT behaviour, not a harness bug; left as is (changing the BT would change the config under test).
  The actors keep the island gate partly stochastic (19 s actor loop vs. robot timing).

### rt_island ideal (gate_rt_island_ideal_g1, 06:28-07:00)

Command: `GOAL_TIMEOUT=200 TEST_TIMEOUT=6000 MODE=rubicon LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" GOALS="$(cat rt_goals_island.txt)" ./run_rt.sh gate_rt_island_ideal_g1 nav_test.py island` (queue_rt2.sh)

**gate_rt_island_ideal_g1**: 10/10 valid succeeded, run valid=True, RTF 0.288-0.355, ctrl_hz_min 9.98
(rtf_settle 0.35; log_counts {'timed out': 1, 'is_path_valid': 1, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 0, 'Control loop missed': 2, 'Optimizer fail': 0, 'terrain_layer': 66, 'Failed to make progress': 14, 'Soft reset triggered': 17})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-2.0, -1.0] | SUCCEEDED  | 0.5 | 42.9 | 129.3 | 0.332 | 4.56 | [-2.492, -1.084, 0.603] | 0.501 | [0.5, -1.2] | 0 | True |
| 2 | [-5.5, -7.0] | SUCCEEDED  | 0.495 | 33.0 | 101.0 | 0.327 | 7.15 | [-5.726, -6.559, 0.509] | 0.458 | [-0.3, -0.9] | 0 | True |
| 3 | [-13.5, -9.0] | SUCCEEDED  | 6.818 | 70.2 | 197.6 | 0.355 | 8.41 | [-7.094, -6.664, 0.49] | 6.693 | [-0.4, 3.6] | 0 | True |
| 4 | [-20.0, -13.0] | SUCCEEDED  | 14.37 | 57.0 | 175.5 | 0.324 | 7.74 | [-7.095, -6.678, 0.49] | 14.223 | [-0.3, 3.7] | 0 | True |
| 5 | [-25.0, -20.0] | SUCCEEDED  | 20.45 | 114.0 | 344.7 | 0.331 | 9.13 | [-7.127, -10.061, 0.523] | 20.401 | [-0.6, 1.5] | 1 | True |
| 6 | [-18.0, -14.0] | SUCCEEDED  | 20.236 | 111.2 | 340.8 | 0.326 | 10.09 | [-0.364, -4.077, 0.639] | 20.344 | [0.1, -1.4] | 0 | True |
| 7 | [-13.0, -6.5] | SUCCEEDED  | 20.217 | 36.1 | 113.6 | 0.317 | 9.67 | [4.845, 3.003, 0.568] | 20.295 | [-0.9, 0.2] | 0 | True |
| 8 | [-12.0, 2.0] | SUCCEEDED  | 19.955 | 45.4 | 155.6 | 0.292 | 9.18 | [5.792, 11.036, 0.425] | 20.001 | [0.4, 1.8] | 0 | True |
| 9 | [-19.0, 7.0] | SUCCEEDED  | 20.149 | 24.0 | 81.8 | 0.294 | 8.66 | [-1.011, 16.075, 0.641] | 20.087 | [0.1, 4.2] | 0 | True |
| 10 | [-11.0, 3.0] | SUCCEEDED  | 20.156 | 43.5 | 151.3 | 0.288 | 9.68 | [6.901, 12.264, 0.426] | 20.167 | [1.1, 0.8] | 0 | True |

**Nav2 says 10/10, ground truth says 0/10 within 0.10 m and 2/10 within 0.5 m.** The `err` column (GT distance to the
goal) equals the EKF error at every goal: the robot reached each goal in its odom frame, but the odom frame
(rough stack: map = odom, wheel odometry + IMU, no exteroceptive correction) drifted by wheel slip:
- G1: 0.50 m slip (one "Failed to make progress" at the start; the diag run drove the same leg with 0.02 m EKF error,
  so it is intermittent).
- **G3-G5: the robot drove into the raised drone pad (Collider01, 0.10-0.13 m step, x -12.3..-7.3) and stayed pressed
  against its east edge**: GT (-7.09, -6.66) at G3 and (-7.10, -6.68) at G4 (it did not move at all during G4 while the
  wheels "drove" 7.7 m), pitch 3.6-3.7 deg; G5 slid 3.4 m south along the edge while odometry counted 9 m. Total slip
  ~20 m; legs 6-10 were then driven correctly RELATIVE to the wrong frame (GT error constant ~20 m).
- Causes: (1) the 0.12 m pad step was not avoided although step_lethal is 0.05 m -> terrain perception / costmap
  question, diagnosed in diag_rt_island_pad (below); (2) **localisation: wheel slip is invisible to the EKF** and
  Nav2's goal checker trusts it -> false SUCCEEDED. nav_test.py counts Nav2's status; for these worlds the GT error is
  the real criterion (summary below uses both).

### rt_island real motor (gate_rt_island_330_g1, 07:00-07:17)

Command: island ideal + `LAUNCH_EXTRA="... motor_model:=true motor_variant:=jgb37_520_12v_330rpm" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner"`

**gate_rt_island_330_g1**: 1/10 valid succeeded, run valid=True, RTF 0.026-0.343, ctrl_hz_min 10.0
(rtf_settle 0.531; log_counts {'timed out': 0, 'is_path_valid': 0, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 0, 'Control loop missed': 3, 'Optimizer fail': 12, 'terrain_layer': 38, 'Failed to make progress': 55, 'Soft reset triggered': 47})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-2.0, -1.0] | ABORTED 105 | 2.108 | 71.2 | 207.7 | 0.343 | 4.93 | [-4.061, -1.442, 0.552] | 0.039 | [0.5, -2.3] | 0 | True |
| 2 | [-5.5, -7.0] | SUCCEEDED  | 0.116 | 41.7 | 141.9 | 0.294 | 5.91 | [-5.602, -6.946, 0.512] | 0.042 | [0.2, -1.1] | 0 | True |
| 3 | [-13.5, -9.0] | ABORTED 105 | 6.823 | 49.7 | 165.8 | 0.3 | 1.51 | [-6.89, -7.311, 0.495] | 0.045 | [-0.1, 1.1] | 0 | True |
| 4 | [-20.0, -13.0] | ABORTED 204 | 14.291 | 0.0 | 0.8 | 0.026 | 0.0 | [-6.89, -7.311, 0.495] | 0.045 | [-0.1, 1.1] | 0 | True |
| 5 | [-25.0, -20.0] | ABORTED 204 | 22.113 | 0.0 | 0.9 | 0.034 | 0.0 | [-6.89, -7.311, 0.495] | 0.045 | [-0.1, 1.1] | 0 | True |
| 6 | [-18.0, -14.0] | ABORTED 204 | 12.969 | 0.0 | 0.9 | 0.034 | 0.0 | [-6.89, -7.311, 0.495] | 0.045 | [-0.1, 1.1] | 0 | True |
| 7 | [-13.0, -6.5] | ABORTED 105 | 6.161 | 40.9 | 136.5 | 0.3 | 0.07 | [-6.891, -7.303, 0.497] | 0.035 | [-0.5, 2.3] | 0 | True |
| 8 | [-12.0, 2.0] | ABORTED 105 | 10.182 | 41.0 | 135.1 | 0.303 | 0.53 | [-7.038, -6.891, 0.49] | 0.01 | [-0.2, 2.2] | 0 | True |
| 9 | [-19.0, 7.0] | ABORTED 204 | 18.332 | 0.0 | 0.9 | 0.032 | 0.0 | [-7.038, -6.891, 0.49] | 0.01 | [-0.2, 2.2] | 0 | True |
| 10 | [-11.0, 3.0] | ABORTED 105 | 10.547 | 41.0 | 134.6 | 0.304 | 0.23 | [-7.082, -6.792, 0.489] | 0.036 | [-0.4, -0.4] | 0 | True |

**1/10 (G2 only, GT 0.116 m).** EKF error stayed <= 0.045 m all run (no slip with the torque-limited motor), so here
Nav2's statuses are honest.
- G1 (-2.0, -1.0): ABORTED 105 at GT (-4.06, -1.44), 2.1 m short: fail-fast progress checker (0.25 m / 8 s) +
  "Failed to make progress"; the slope critic rejected 60-75 % of rollouts as "uphill" (spawn -> G1 climbs 0.09 m over 4
  m, ~1.3 deg mean, but local mesh facets exceed the 2.0-2.5 deg motor limit). Motor/terrain limit (as designed).
- **G3 (-13.5, -9.0): robot stopped at the raised pad's east edge, GT (-6.89, -7.31)** — the same spot the ideal robot
  hit — and never moved again: G7/G8/G10 ABORTED 105 with 0.07-0.53 m of path, the backup recovery itself failed
  ("Exceeded time allowance before reaching the DriveOnHeading goal"), planner plans "ok" but over 100 % unknown
  terrain. Pitch 1.1-2.3 deg at the edge. Most likely a wheel against the 0.12 m pad face with the 1.1 kg.cm-stall
  motor unable to drive off it (motor telemetry was not recorded, so this is inferred, not proven).
- G4/G5/G6/G9: ABORTED 204 (GOAL_OUTSIDE_MAP) in < 1 s: with the robot stuck at the pad these goals were 13-22 m away,
  outside the 20 x 20 m rolling global costmap. **Cascade of the G3 failure, not a navigation result** (test-design
  weakness: legs <= 9 m only hold if the previous goal was reached).

Why the pad is hit (both configs), from diag_rt_island_pad (spawned at G2 (-5.5, -7.0) FACING the pad, yaw pi, same
goal): the D435i saw the pad edge (64 step-lethal cells within 1.5 m, true step 0.07-0.09 m at those cells), the
robot drove round the pad's south side and SUCCEEDED (status 4). In the gates the robot arrives at G2 facing EAST
(nav_test.py sends every goal with yaw 0 = +x of the start frame), i.e. with its only depth camera pointing away from
the pad. The 0.12 m pad is below the 0.42 m scan plane and the ToFs only detect drops, so in the ideal config (base
MPPI, no PathAngleCritic) the omni robot crabs/backs west into terrain it has never seen and pushes into the edge;
with the planner overlay (PathAngleCritic) it turns, but starts from the same blind spot 1.6 m from the edge.
Cause: **perception coverage (front-only D435i, sub-scan-plane obstacle) + goal heading convention**, not a harness bug.

### rt_inspection ideal (gate_rt_inspection_ideal_g1, 07:21-07:57)

Command: `GOAL_TIMEOUT=200 TEST_TIMEOUT=6000 MODE=rubicon LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" GOALS="$(cat rt_goals_inspection.txt)" ./run_rt.sh gate_rt_inspection_ideal_g1 nav_test.py inspection` (queue_rt3.sh)

**gate_rt_inspection_ideal_g1**: 2/10 valid succeeded, run valid=True, RTF 0.349-0.497, ctrl_hz_min 8.63
(rtf_settle 0.367; log_counts {'timed out': 1, 'is_path_valid': 1, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 39, 'Control loop missed': 15, 'Optimizer fail': 245, 'terrain_layer': 83, 'Failed to make progress': 40, 'Soft reset triggered': 736})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-19.7, -19.8] | ABORTED 105 | 1.599 | 180.0 | 495.6 | 0.363 | 9.97 | [-21.023, -20.697, 4.291] | 0.057 | [2.9, 2.2] | 0 | True |
| 2 | [-23.6, -20.6] | SUCCEEDED  | 0.05 | 14.7 | 42.2 | 0.35 | 2.66 | [-23.557, -20.625, 4.562] | 0.022 | [7.5, 4.0] | 0 | True |
| 3 | [-25.5, -22.5] | SUCCEEDED  | 0.123 | 11.0 | 31.6 | 0.349 | 2.66 | [-25.377, -22.507, 4.732] | 0.084 | [12.9, 7.4] | 0 | True |
| 4 | [-21.1, -25.3] | ABORTED 105 | 2.601 | 143.0 | 396.2 | 0.361 | 3.41 | [-23.284, -23.888, 4.643] | 0.383 | [8.9, 3.2] | 0 | True |
| 5 | [-17.9, -26.4] | CANCELED  | 3.681 | 202.0 | 570.0 | 0.354 | 17.88 | [-21.539, -25.842, 4.929] | 0.636 | [-1.9, 5.0] | 0 | True |
| 6 | [-13.9, -24.8] | ABORTED 104 | 7.804 | 151.3 | 428.1 | 0.353 | 15.03 | [-21.443, -22.799, 4.481] | 0.647 | [-3.2, 4.8] | 0 | True |
| 7 | [-14.0, -22.5] | ABORTED 104 | 7.45 | 14.7 | 39.7 | 0.371 | 0.01 | [-21.445, -22.791, 4.48] | 0.649 | [-3.2, 4.4] | 0 | True |
| 8 | [-17.0, -20.0] | ABORTED 104 | 5.244 | 8.6 | 17.7 | 0.487 | 0.0 | [-21.444, -22.785, 4.48] | 0.654 | [-3.0, 4.4] | 0 | True |
| 9 | [-21.0, -20.3] | ABORTED 104 | 2.524 | 7.6 | 15.2 | 0.497 | 0.0 | [-21.444, -22.785, 4.48] | 0.654 | [-3.0, 4.4] | 0 | True |
| 10 | [-22.6, -22.6] | ABORTED 104 | 1.171 | 8.8 | 18.2 | 0.484 | 0.0 | [-21.444, -22.785, 4.48] | 0.654 | [-3.0, 4.4] | 0 | True |

**2/10** (G2 GT 0.05 m, G3 GT 0.123 m — both downhill/contour legs to the west; G3 sits on the 12.8 deg spot, roll
12.9 deg, stability margin still 30.9 deg).
- G1: ABORTED 105 at (-21.02, -20.70), 1.6 m short — exactly the bowl trap seen in smoke and diag_rt_inspection
  (robot-relative uphill >= 7.5 deg lethal all round). **Terrain vs configured uphill limit.**
- G4 (-21.1, -25.3), uphill 0.14 m: ABORTED 105 after 3.4 m of path at (-23.28, -23.89). Same rule (the leg is a
  5-7 deg climb with steeper facets). **Terrain / uphill limit.**
- G5 (-17.9, -26.4, the crest): CANCELED at 200 s, 17.9 m of wandering, 3.7 m short. **Terrain / uphill limit.**
- G6 (-13.9, -24.8): ABORTED 104 after 15 m of detours that ended INSIDE the marker-pole cluster at (-21.44, -22.79),
  0.5 m from pole box1_black2 (robot half-width 0.36 m): footprint in lethal/inscribed cost -> 143x "Optimizer fail to
  compute path", 181x trajectory-validator soft resets, spin and backup recoveries refused ("Collision Ahead").
  EKF error had grown to 0.65 m on the slopes (2D EKF; GT shows the real pose). **Controller / footprint in the pole
  cluster after uphill-forced detours.**
- G7-G10: ABORTED 104 (controller patience) in 8-15 s with 0.00-0.01 m of path — the robot is still wedged at the
  pole; **cascade of G6, not independent navigation results**.

### rt_inspection real motor (gate_rt_inspection_330_g1, 07:57-08:22)

Command: inspection ideal + `LAUNCH_EXTRA="... motor_model:=true motor_variant:=jgb37_520_12v_330rpm" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner"`

**gate_rt_inspection_330_g1**: 0/10 valid succeeded, run valid=True, RTF 0.317-0.331, ctrl_hz_min 9.87
(rtf_settle 0.344; log_counts {'timed out': 1, 'is_path_valid': 1, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 18, 'Control loop missed': 14, 'Optimizer fail': 29, 'terrain_layer': 53, 'Failed to make progress': 114, 'Soft reset triggered': 426})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-19.7, -19.8] | ABORTED 105 | 1.16 | 91.6 | 276.3 | 0.331 | 8.9 | [-20.796, -20.179, 4.33] | 0.042 | [-0.7, -7.2] | 0 | True |
| 2 | [-23.6, -20.6] | ABORTED 105 | 2.055 | 41.2 | 127.7 | 0.323 | 1.65 | [-21.611, -21.116, 4.375] | 0.049 | [7.0, -6.0] | 0 | True |
| 3 | [-25.5, -22.5] | ABORTED 105 | 4.194 | 45.3 | 139.9 | 0.324 | 0.45 | [-21.52, -21.177, 4.373] | 0.049 | [5.7, -7.9] | 0 | True |
| 4 | [-21.1, -25.3] | ABORTED 105 | 4.126 | 32.8 | 101.8 | 0.322 | 0.14 | [-21.516, -21.195, 4.374] | 0.027 | [4.9, -8.1] | 0 | True |
| 5 | [-17.9, -26.4] | ABORTED 105 | 6.295 | 33.0 | 103.1 | 0.32 | 0.18 | [-21.539, -21.263, 4.384] | 0.038 | [3.6, -9.0] | 0 | True |
| 6 | [-13.9, -24.8] | ABORTED 105 | 8.399 | 41.0 | 128.0 | 0.32 | 0.14 | [-21.515, -21.257, 4.381] | 0.033 | [3.2, -9.7] | 0 | True |
| 7 | [-14.0, -22.5] | ABORTED 105 | 7.649 | 32.9 | 104.0 | 0.317 | 0.14 | [-21.558, -21.329, 4.393] | 0.049 | [2.6, -8.7] | 0 | True |
| 8 | [-17.0, -20.0] | ABORTED 105 | 4.743 | 33.0 | 103.7 | 0.318 | 0.29 | [-21.5, -21.5, 4.405] | 0.059 | [-0.2, -9.4] | 0 | True |
| 9 | [-21.0, -20.3] | ABORTED 105 | 0.286 | 46.0 | 142.2 | 0.323 | 1.96 | [-20.772, -20.473, 4.299] | 0.041 | [-6.7, -2.9] | 0 | True |
| 10 | [-22.6, -22.6] | ABORTED 105 | 2.843 | 41.0 | 128.0 | 0.32 | 0.33 | [-20.584, -20.596, 4.306] | 0.057 | [-7.0, 5.0] | 0 | True |

**0/10.** EKF error <= 0.06 m throughout (no slip), so the statuses are honest. All 10 ABORTED 105 (fail-fast progress
checker 0.25 m / 8 s, 114x "Failed to make progress").
- G1: the robot rolled down into the same hollow as the ideal robot ((-20.80, -20.18), 1.16 m short), then sat on an
  8-9.7 deg pitch slope at (-21.5, -21.2) for G2-G8, moving 0.14-0.45 m per goal and slowly sliding down (GT y
  -21.12 -> -21.50). G9 ended 0.29 m from its goal only because it is downhill from there.
- The direction-aware planner DID find switchback routes within the 2.0 deg uphill limit (e.g. "10.54 m (straight
  2.09), 14 corners, 4 hairpins, max up 2.0") — the robot could not execute them: the slope critic rejected on average
  57 % of MPPI rollouts as over the uphill limit, and on 7-10 deg ground the motor is beyond its HOLD limit (2.8 deg
  for this motor, slope_limits/README), so the robot cannot even stop on the slope, let alone turn onto a contour line.
- Cause: **motor limit** (JGB37-520 330 rpm, eta 0.297: climb 2.0-2.5 deg, hold 2.8 deg) on a site whose typical facet
  grade is 7-10 deg. Not a harness or config bug.

### rt_island ideal_planner, supplementary (gate_rt_island_idealplanner_g1, 08:22-08:47)

Command: island ideal + `NAV_ARGS="motor_variant:=ideal_planner"` (the "ideal" arm of the current Rubicon campaign).
Per its header (masqiller_navigation/config/terrain_motor_ideal_planner.yaml) this overlay changes ONLY the global
planner (direction-aware SlopeLatticePlanner, uphill soft from 7.5 / lethal 20 deg, unseen_cost 0) and the BT (base BT +
IsGoalNearby 0.5 m replanning); the controller is the base MPPI **without PathAngleCritic** (same as the ideal gate).
Purpose: see whether a slope-aware global plan avoids the pad push of the ideal run. (Correction: an earlier draft of
this section said the overlay adds PathAngleCritic; it does not.)


**gate_rt_island_idealplanner_g1**: 10/10 valid succeeded, run valid=True, RTF 0.312-0.354, ctrl_hz_min 10.0
(rtf_settle 0.331; log_counts {'timed out': 0, 'is_path_valid': 0, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 0, 'Control loop missed': 1, 'Optimizer fail': 0, 'terrain_layer': 54, 'Failed to make progress': 2, 'Soft reset triggered': 3})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-2.0, -1.0] | SUCCEEDED  | 0.069 | 16.6 | 53.4 | 0.312 | 4.18 | [-2.069, -1.011, 0.61] | 0.011 | [-0.7, -0.9] | 0 | True |
| 2 | [-5.5, -7.0] | SUCCEEDED  | 3.939 | 105.9 | 316.3 | 0.335 | 7.48 | [-3.386, -3.677, 0.548] | 3.934 | [-0.2, -1.0] | 0 | True |
| 3 | [-13.5, -9.0] | SUCCEEDED  | 4.626 | 36.9 | 111.9 | 0.33 | 8.22 | [-10.727, -5.297, 0.469] | 4.586 | [0.6, -0.7] | 0 | True |
| 4 | [-20.0, -13.0] | SUCCEEDED  | 6.306 | 36.1 | 110.6 | 0.326 | 7.7 | [-16.579, -7.703, 0.468] | 6.241 | [-1.0, -1.6] | 0 | True |
| 5 | [-25.0, -20.0] | SUCCEEDED  | 6.749 | 52.4 | 161.3 | 0.325 | 8.67 | [-21.344, -14.327, 0.318] | 6.682 | [-0.8, -2.5] | 0 | True |
| 6 | [-18.0, -14.0] | SUCCEEDED  | 4.011 | 84.4 | 260.7 | 0.324 | 9.91 | [-16.535, -10.266, 0.493] | 4.08 | [0.5, -2.6] | 0 | True |
| 7 | [-13.0, -6.5] | SUCCEEDED  | 4.035 | 24.3 | 76.0 | 0.319 | 9.01 | [-11.733, -2.669, 0.488] | 4.098 | [0.6, -0.7] | 0 | True |
| 8 | [-12.0, 2.0] | SUCCEEDED  | 3.982 | 29.6 | 83.6 | 0.354 | 9.12 | [-10.868, 5.817, 0.492] | 4.007 | [-0.9, 1.1] | 0 | True |
| 9 | [-19.0, 7.0] | SUCCEEDED  | 3.825 | 43.0 | 128.5 | 0.335 | 8.76 | [-16.165, 9.568, 0.577] | 3.817 | [2.1, -0.5] | 0 | True |
| 10 | [-11.0, 3.0] | SUCCEEDED  | 4.208 | 26.6 | 81.6 | 0.326 | 8.9 | [-8.091, 6.04, 0.518] | 4.224 | [-0.4, -0.2] | 0 | True |

**Nav2 10/10, GT-verified 1/10** (only G1 within 0.10 m). This is NOT a 10/10 result.
- G1 OK (GT 0.069 m, EKF 0.011 m).
- G2: Nav2 SUCCEEDED after 105.9 sim s with 7.48 m of odometry path, but the robot really stopped at GT (-3.39, -3.68),
  3.94 m short; the EKF error at the end equals the GT error (3.93 m), so odometry over-counted by ~3.9 m (the wheels
  turned while the body did not move as much = wheel slip, invisible to the wheel-odom + IMU EKF of the rough stack,
  which has no map=odom correction). Every later leg was driven correctly *relative to the shifted frame*: GT errors
  3.8-6.7 m all match the EKF errors within 0.1 m, and the final points are offset from the goals by roughly the same
  vector. One extra drift step (4.0 -> 6.3 -> 6.7 m) happened during G3-G5.
- The pad hypothesis is only partly tested: this run had no 20 m wheel-spin episode like the ideal run's G3-G5, but
  nav_test.py records only per-goal end points (no GT track). The G3 end point (-10.73, -5.30) is 0.5 m north of the
  pad's north edge (Collider01 5 x 5 m at (-9.79, -8.32) -> y -5.82), and the extra 1.7 m of drift appears in G3-G4,
  so a short pad contact there cannot be ruled out. The blind-crab condition itself was still present: in the slip
  diagnosis below the robot drove G1 -> G2 (bearing about -120 deg) with its body yaw at +7..+17 deg, i.e. crabbing
  backwards, and every G2 plan in the gate log reports "unknown 100%" (no camera cells along the path).
- The G2 slip spot has no geometry: the collision mesh within 1 m of (-3.39, -3.68) is 6 triangles with max tilt 2.6 deg
  (no step, no edge). The 0.5 m slip of the ideal run at G1 ((-2.49, -1.08)) is also on featureless ground. The three
  walking actors (triangle_actor 1-3, loops (-2,2) -> (-8.4,-1) -> (-5.4,-4.4)) are skin-only (no collision element,
  so gz physics ignores them) and their paths pass 1.4-2.3 m away from (-3.39, -3.68).
- All RT worlds use DART with the **bullet** collision detector (REPORT.md section 13.5: adopted in rt_rubicon,
  rt_inspection, rt_maze and rt_island to stop the wheels sinking into trimesh terrain, 4.2 mm vs ODE). A bullet
  trimesh contact artefact (wheel snagging on internal triangle edges) was one candidate; the slip diagnosis below
  makes a static-geometry cause unlikely (same path, no slip).
- Cause: **localisation (undetected wheel slip)**, physical trigger open. Not a harness bug (Nav2 statuses are
  reported as received; the GT columns expose them).

### rt_inspection eta06 what-if, optional (gate_rt_inspection_eta06_g1, 08:48-09:16)

Command: inspection 330 with `motor_variant:=jgb37_520_12v_330rpm_eta06` (same JGB37-520 330 rpm motor, gearbox efficiency
0.6 instead of 0.297: a what-if for a better gearbox, NOT a different motor) and `NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_eta06_planner"`.
Limits (slope_limits/README.md): uphill hold / climb@0.1 / cruise@0.3 = 6.7 / 6.1 / 4.9 deg (vs 2.9 / 2.6 / 2.0 at eta 0.297).


**gate_rt_inspection_eta06_g1**: 2/10 valid succeeded, run valid=True, RTF 0.319-0.529, ctrl_hz_min 9.83
(rtf_settle 0.353; log_counts {'timed out': 1, 'is_path_valid': 1, 'Failed to create a plan': 0, 'Planning algorithm': 0, 'exceeded maximum': 0, 'Collision Ahead': 9, 'Control loop missed': 12, 'Optimizer fail': 23, 'terrain_layer': 63, 'Failed to make progress': 92, 'Soft reset triggered': 236})

| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [-19.7, -19.8] | ABORTED 105 | 0.543 | 44.4 | 133.9 | 0.332 | 2.51 | [-20.106, -20.162, 4.392] | 0.047 | [-1.9, -9.8] | 0 | True |
| 2 | [-23.6, -20.6] | ABORTED 105 | 0.984 | 68.7 | 211.4 | 0.325 | 4.84 | [-22.864, -21.253, 4.463] | 0.126 | [0.7, -2.4] | 0 | True |
| 3 | [-25.5, -22.5] | ABORTED 105 | 2.942 | 33.8 | 103.2 | 0.327 | 0.66 | [-22.775, -21.391, 4.459] | 0.135 | [-0.1, -1.6] | 0 | True |
| 4 | [-21.1, -25.3] | ABORTED 105 | 4.243 | 84.5 | 259.1 | 0.326 | 4.8 | [-19.551, -21.349, 4.442] | 0.098 | [0.2, -9.2] | 0 | True |
| 5 | [-17.9, -26.4] | ABORTED 105 | 5.772 | 46.7 | 146.5 | 0.319 | 0.86 | [-19.177, -20.771, 4.455] | 0.101 | [-0.4, -4.6] | 0 | True |
| 6 | [-13.9, -24.8] | ABORTED 105 | 4.553 | 71.9 | 222.3 | 0.323 | 7.0 | [-14.969, -20.374, 4.595] | 0.234 | [-2.1, -12.5] | 0 | True |
| 7 | [-14.0, -22.5] | ABORTED 105 | 1.954 | 87.1 | 267.0 | 0.326 | 5.34 | [-14.867, -20.749, 4.648] | 0.262 | [-4.1, -9.1] | 0 | True |
| 8 | [-17.0, -20.0] | SUCCEEDED  | 0.211 | 24.9 | 77.2 | 0.323 | 2.4 | [-16.994, -19.789, 4.516] | 0.174 | [-4.7, 2.8] | 0 | True |
| 9 | [-21.0, -20.3] | SUCCEEDED  | 0.077 | 41.7 | 110.7 | 0.376 | 4.32 | [-20.961, -20.234, 4.318] | 0.107 | [3.0, -6.9] | 0 | True |
| 10 | [-22.6, -22.6] | ABORTED 105 | 2.827 | 33.0 | 62.4 | 0.529 | 0.42 | [-21.167, -20.163, 4.327] | 0.138 | [3.4, -4.7] | 0 | True |

**2/10** (G8 0.21 m, G9 0.077 m; GT-verified as well: G8 is outside the 0.10 m bar but within xy tolerance + EKF
error 0.17 m). EKF error <= 0.26 m throughout (no large slip), so the other statuses are honest.
- Better than eta 0.297 (0/10): the robot actually moved (path 0.4-7.0 m per goal vs 0.14-0.45 m), reached the west
  basin floor (G2 1.0 m short), climbed east to (-14.97, -20.37) in G6, and got G8 / G9 on contour/downhill legs.
- Still motor-limited: final pitch 9-12.5 deg on G1, G4, G6, G7 = above the eta 0.6 hold limit (6.7 deg); all eight
  failures are 105 (fail-fast progress checker 0.25 m / 8 s, 92x "Failed to make progress", 236 soft resets).
  G3 (-25.5, -22.5), G4/G5 (south rim, -25..-26 y) and G6/G7 (east) need sustained 7-10 deg climbs out of the
  hollow, which exceed even the eta 0.6 envelope.
- Cause: **motor limit** (also at eta 0.6) for G1-G7. G10 (moved 0.42 m from G9's end at pitch 4.7 deg, i.e.
  inside the eta 0.6 envelope) is NOT explained by the motor; with no trace recorded the cause is open (candidates:
  the robot-relative 7.5 deg uphill-lethal rule boxing it in, as in diag_rt_inspection, or the pole cluster near
  (-21.4, -22.8)). No harness or config bug found.

### diag_rt_island_slip (09:17-09:23, rt_diag.py, ideal_planner overlay, spawn at G1 (-2.0, -1.0) yaw 0, goal G2)

Purpose: reproduce the 3.9 m odometry over-count of gate_rt_island_idealplanner_g1 G2 with GT and odom sampled every
5 sim s. Result: **not reproduced.** SUCCEEDED, final GT (-5.36, -6.97) = 0.15 m from G2; odom-vs-GT error never above
0.16 m. The robot passed GT (-3.66, -3.83), 0.3 m from the gate's stop point (-3.39, -3.68), at 0.4 m/s
(t 30 -> 45 s: 6 m) without slipping. So a fixed feature of the terrain (or bullet trimesh edge) on that path is
unlikely to be the trigger.

What differed in the gate (from the G2 planner log, 200 replans; the start of each plan is the robot's odom pose):
the robot crept at about 0.05 m/s for ~100 sim s (odom (4.14, 0.52) -> (0.94, -5.02), 6.4 m) while GT moved only 3.0 m
(G1 end (-2.07, -1.01) -> (-3.39, -3.68)): the odometry over-counted ~2x during a long slow creep along a path that
was 55-100 % unseen. No controller, collision-monitor or steer-gate warning was logged in the G2 window (the three
"steer gate not aligned" warnings are at G1 start, G4 and G6). Why it crept and what the wheels were doing (scrubbing
with misaligned modules, motor-free ideal wheels spinning on a contact, or something else) cannot be told from the
logs: nav_test.py does not record wheel/steer telemetry. **Open**; next step would be a trace run recording
/joint_states + /cmd_vel + GT for the whole G1 -> G2 leg starting from the gate's spawn.

## Summary (all runs valid=True, keep-up OK, domain 43 / plan3, one sim at a time)

"Nav2" = Nav2 SUCCEEDED out of 10 valid goals. "GT <= 0.10 / <= 0.25" = how many of those successes really ended
within that distance of the goal by ground truth (0.25 m allows for SLAM drift in the maze stack). No g2 reruns: the
only harness bug found (common.py domain assert) blocked every run before it started and was fixed before g1, and
no other harness/config bug affected any result. Safety limits and the motor model were not changed.

| world | config | tag | Nav2 | GT <= 0.10 | GT <= 0.25 | RTF | main failure causes |
|---|---|---|---|---|---|---|---|
| rt_maze | ideal | gate_rt_maze_ideal_g1 | 7/10 | 4 | 5 | 0.349-0.50 | G4 controller/goal precision (0.72 m robot across a 1 m dead end at goal yaw 0); G9-G10 controller stuck in 1 m zigzag slots |
| rt_maze | 330 | gate_rt_maze_330_g1 | 8/10 | 5 | 8 | 0.333-0.491 | G4 same as ideal; G8 stuck in a 1 m slot; motor only slows legs (G7 109 vs 71 s) |
| rt_island | ideal | gate_rt_island_ideal_g1 | 10/10 | 0 | 0 | 0.288-0.355 | localisation: ~20 m of undetected wheel slip pushing blind (crabbing, camera facing away) into the 0.10-0.13 m pad edge; later legs offset by up to 20 m |
| rt_island | 330 | gate_rt_island_330_g1 | 1/10 | 0 | 1 | 0.026-0.343 | G3 stuck at the pad edge (weak motor + edge, inferred); G4/5/6/9 204 goal outside the 20 m rolling map (cascade); G1/7/8/10 105 no progress |
| rt_island | ideal_planner (suppl.) | gate_rt_island_idealplanner_g1 | 10/10 | 1 | 1 | 0.312-0.354 | localisation: 3.9 m odom over-count during a slow creep on G2 (not reproduced in a single-leg diag; trigger open) |
| rt_inspection | ideal | gate_rt_inspection_ideal_g1 | 2/10 | 1 | 2 | 0.349-0.497 | terrain/config: 7.5 deg robot-relative uphill-lethal rule traps the robot in a hollow (G1, G4, G5); G6 wedged by the pole cluster; G7-G10 104 cascade |
| rt_inspection | 330 | gate_rt_inspection_330_g1 | 0/10 | 0 | 0 | 0.317-0.331 | motor limit: 7-10 deg site vs 2.0-2.8 deg climb/hold; switchback plans found but cannot be driven |
| rt_inspection | eta06 (optional) | gate_rt_inspection_eta06_g1 | 2/10 | 1 | 2 | 0.319-0.529 | motor limit still (9-12.5 deg vs 6.7 deg hold); G10 open |

The island ideal "10/10" and ideal_planner "10/10" are **false successes**: the rough stack has no map->odom
correction, so wheel slip shows up only in the GT columns. Read the island results by the GT columns.

## Open items (not fixed here; each needs a decision beyond this task)

1. Undetected wheel slip in the rough stack (static map=odom, wheel-odom + IMU EKF) gives false SUCCEEDED (island
   ideal, ideal_planner). Needs a slip detector (wheel speed vs IMU/visual odometry) or a global localisation source.
   The trigger of the ideal_planner G2 creep/slip is unknown; the next step is a trace run with /joint_states,
   /cmd_vel and GT.
2. Blind driving: the base MPPI (no PathAngleCritic) on an Omni model crabs and reverses, and the only depth sensor is
   the front D435i, so the robot often drives into cells it has never seen ("unknown 100 %" plans; island pad push).
   The goal yaw 0 used by nav_test.py makes this worse at legs whose direction is far from +x.
3. The 7.5 deg robot-relative uphill-lethal rule (base terrain_layer, also in the ideal config) traps the robot in
   the inspection hollows. It is a deliberate base setting (motor proxy). Not loosened here (safety/limit setting).
4. Footprint vs 1 m maze corridors and slots: a 0.48 x 0.72 m robot with 0.02 m padding fits but cannot satisfy the
   0.07 m goal tolerance at goal yaw 0 across a dead-end (maze G4), and MPPI gets stuck in the zigzag slots.
5. Leg cascades: after a failed leg, the next goal can be more than 10 m away, outside the 20 x 20 m rolling global
   costmap (204), or blocked (104/105). Goals are chained without returning to a known point.
6. Actors (island): the walking actors have no collision but produce step-lethal cells; a goal on an actor's path
   can be rejected with 206 GOAL_OCCUPIED (island smoke G1), and the Lyrical default BT does not recover from 206.
7. rt_inspection is beyond the JGB37-520 330 rpm motor's hold limit on most of the marker field (also at eta 0.6).
   That is a site/motor mismatch, not a navigation bug. The motor stays fixed.
8. README_roboterrain.md still says the RT worlds use the ODE collision detector; they use bullet (REPORT.md 13.5).
   Doc mismatch only, not edited.

## Files

- Modified: `planning/common.py` (PLAN_DOMAIN-aware domain assert). Backup `results/common.py.pre_rtgates`.
- New: `planning/run_rt.sh`, `planning/rt_table.py`, `planning/rt_diag.py`, `planning/rt_goals_{maze,inspection,island}.txt`,
  `planning/queue_rt.sh`, `queue_rt2.sh` ... `queue_rt6.sh`, `queue_rt_diag.sh`, and this file.
- Not changed: nav_test.py (no `results/nav_test.py.pre_rtgates` was created), run.sh, harness.sh, any params or world,
  PROGRESS_LOG.md.
- Results: `planning/results/gate_rt_*_g1.{txt,cmd}`, `planning/results/diag_rt_*.txt`; logs and diag npz files in
  `planning/logs/`.
