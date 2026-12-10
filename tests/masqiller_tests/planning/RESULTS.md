# Stage C planning: results (in progress)

Stack: ROS 2 Lyrical, Gazebo Sim 10, Nav2. Tests run in ROS_DOMAIN_ID 88 / GZ_PARTITION plan1 via harness.sh,
which uses the shared sim_gate.sh. Sensor mount v2 (RPLIDAR /scan, D435i at the deck front pitched 30 deg down)
from 01:35 on.

## Step 1: Elevation map (B4): built and measured
- `masqiller_navigation/scripts/elevation_mapper.py` (numpy): D435i depth (stride 4, 0.25-4 m) -> robot-centred
  rolling 8 x 8 m grid at 5 cm in `odom`. Fusion: highest point per cell and frame, 1D Kalman update
  (sigma = 3 mm + 0.004 d^2 + attitude term), gate/reset for changed cells, time process noise.
  Base tilt comes from the IMU roll/pitch; base z is integrated from the twist (the EKF is 2D).
  Layers: height, variance, slope (median gradient, robust to steps), step (3x3 max-min minus slope rise),
  roughness, grad_x/y. Output `/elevation_map/cells` (PointCloud2, one point per cell) and `/elevation_map/height`.
- Run `elev_steps` (validation_courses, driving between the C3 60 and 75 mm steps, 4 m at 0.2 m/s):
  - off-edge cells (13 696): mean +0.1 mm, RMSE 2.0 mm, max 6.7 mm, **100 % within 2 cm**
    (by range: 0-1 m RMSE 2.6 mm, 3-5 m RMSE 1.4 mm);
  - edge cells (282, vertical faces): 72 % within 2 cm (a 2.5D map cannot represent a face);
  - step tops: 60.8 mm (GT 60) and 75.8 mm (GT 75), step layer max 61 / 76 mm, floor slope p95 0.23 deg;
  - **both steps marked lethal 2.6 m before the up-edge** (first map), vs < 0.4 m with the ToFs;
  - 31 floor cells next to the edges are also lethal (the 3x3 step window spreads the edge by one cell);
  - CPU: fusion 49 ms per frame (6 Hz cap), layers 66 ms (4 Hz).
  - Caveat: the sim depth is noise-free and the EKF had 0.0 m drift on this straight run.
- Queued, not yet read: `elev_slopes` (C1 15/20 deg boards), `elev_climb10` (driving up the 10 deg board: tests
  the z integration), `elev_ditch` (C4/C5) -> results/elev_*.txt (`queue_elev.sh`).

### Edge false positives: fixed (offline check)
- The step layer is now directional: the drop from a cell to the lower of the next 1-2 cells in each of 8 directions,
  minus the drop the median gradient explains. Only the high side of an edge is marked.
- Re-computed on the recorded elev_steps map: false lethal floor cells 31 -> 0. The kerb band is 2 cells on top
  (74 / 72 cells on the 60 / 75 mm steps). A synthetic 20 deg ramp gives at most 18 mm of step (below the 20 mm free level).

### elev_climb10 (drive up the C1 10 deg board): z drift found and fixed
- Re-scored with a slope-aware edge mask (analyze_elev.py): 10 deg board 508 cells, 88 % within 2 cm,
  RMSE 1.1 cm, map slope 11.1 deg (GT 10). The 5 deg board's free top edge (106 mm drop) is lethal (correct).
  The 15 deg board cells read the floor under the free-standing plank (an overhang; GT counts the top surface).
- Bug: the integrated base z ended +2.3 cm high after 0.6 m of climb (+22 %). It used body pitch (12.3 deg, which
  includes the suspension tilt) instead of the 10 deg surface grade. Floor cells mapped afterwards were +1.2 cm
  (68 % within 2 cm).
- Fix: z now integrates the elevation map's median gradient under the robot (independent of any z offset), with
  the IMU pitch as fallback. The re-run elev_climb10b is queued.

## Step 2: Traversability layer (C2): built, unit-tested, not yet run in Nav2
- New package `masqiller_terrain_layer`: C++ `nav2_costmap_2d::CostmapLayer` plugin
  `masqiller_terrain_layer::TraversabilityLayer`. It subscribes to `/elevation_map/cells` and `/joint_states`,
  keeps a rolling memory grid and max-combines into the master costmap.
  - step: lethal >= 50 mm, cost from 20 mm;
  - slope: lethal at (min(fore/aft limit(lift) 24/22/20, side limit(width, lift) narrow 18->13, mid/wide 30) - 2 deg);
  - uphill: grade along the robot->cell line, cost from 4 deg and lethal from 7.5 deg (the 330 rpm motor climbs only ~5-8 deg);
  - roughness: 1..4 cm -> 120;
  - the footprint area is cleared.
  - gtest: 3/3 pass.
- Added to the local and global costmaps in nav2_params.yaml (before inflation).

## Step 3: Dynamic footprint (C3): built, not yet run
- `footprint_publisher.py`: width joints -> Polygon on /local_costmap/footprint and /global_costmap/footprint
  (y = 0.36 + q per side, x +-0.24). nav_test.py FOOTPRINT_TEST=1 commands widths +0.08 / -0.10 / 0 and records
  the published footprint.

## Step 4: Kerb / planner fixes: config done, 10-goal run not yet done
- The is_path_valid timeouts came from bt_navigator `default_server_timeout: 20` (ms). Raised to 300 ms.
- nav.launch.py: terrain:=true (elevation map + footprint) by default; lidar:=l2|2d follows the mount (2d: no
  cloud_to_scan, SLAM on /scan).
- To run: `PART=plan1 FOOTPRINT_TEST=1 ./run.sh nav_terrain1 nav_test.py flat`
  (baseline: `NAV_ARGS="terrain:=false" ./run.sh nav_base nav_test.py flat`).

## Step 5: Rubicon gate: prepared, not run
- MODE=rubicon in nav_test.py: slam:=false + static map->odom, params from make_rough_params.py (no static/ToF
  obstacle layers, /scan marking 1.2 m).
- Suggested: `LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" MODE=rubicon
  GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
  ./run.sh rub1 nav_test.py rubicon -8.5 -1.0 4.25 1.5708`.
  These goals sit in the gentle area x -11.5..-6.5, y -2..2 (heightmap slope <= ~13 deg, rocks are at y < -3.9).

## Run queue (sequential, domain 88 / plan1, each through sim_gate.sh)
queue_elev.sh (climb10, ditch) -> queue_main.sh (elev_slopes, nav_terrain1 with FOOTPRINT_TEST, nav_base1 with
terrain:=false, slam_a1m8_flat, slam_a1m8_walled) -> queue_gates.sh (gate_rubicon1, gate_yosemite1: 46 m from the
meadow at (216.5,-20.5) to the talus at (178.5,5.5), 10 goals, stability_guard on). Results go to results/<tag>.txt.
nav_test.py now also reports succeeded_gt_10cm (xy_goal_tolerance lowered to 0.07 m).
