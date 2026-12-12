# Suite B: RoboTerrain worlds (`rt_*`)

Four environments from [RoboTerrain](https://github.com/jackvice/RoboTerrain) (Jack Vice, Gazebo
Fortress / ROS 2 Humble) ported to Gazebo Sim 10 (Jetty) / ROS 2 Lyrical for the swerve rig.
Everything is local (no Fuel download at run time). Suite B lives only in `worlds/roboterrain`,
`models/roboterrain`, `config/roboterrain`, `scripts/roboterrain`, `src/roboterrain`,
`media/roboterrain`, `third_party/roboterrain`, `cmake/roboterrain.cmake` and this file.

| Key | gz world | Upstream file (`roverrobotics_gazebo/worlds/`) | What it is | Spawn x y z yaw |
|-----|----------|-----------------------------------------------|------------|-----------------|
| `rt_maze` | `maze` | `maze.sdf` | 20 x 20 m walled arena, 36 box obstacles, flat floor | -2 0 0.25 1.571 |
| `rt_inspection` | `inspect` | `inspection_boxes_v4.world` (default of upstream `Leo_rover_lidar.launch.py`) + actors from `dynamic_obstacles/` | Clearpath inspection site mesh, 21 marker poles, 3 walking actors (`linear`, `diag`, `triangle`) | -19.5 -22.1 4.75 0.785 (upstream metrics spawn) |
| `rt_rubicon` | `challenge` | `rubicon.sdf` (Fuel *Rubicon*) | rocky pine-forest clearing, 37.5 m heightmap, 240 rock/stump/tree colliders | -6.5 -2.5 4.1 1.571 |
| `rt_island` | `moon` | `island.sdf` (Fuel *Null Island* + *Coast Water*) + actors from `dynamic_obstacles/` | island with runway and drone pads, animated water, 3 walking actors (`triangle`, `triangle2`, `triangle3`) | -6.2 -1.52 0.8 0 (upstream metrics spawn) |

World names are the upstream ones, so upstream topic/service names (`/world/inspect/...`) still apply.
Spawn poses were checked by dropping the rig there and driving 4 m straight ahead (yaw).

## What was changed

* All plugins are gz-sim 10 systems: `gz-sim-{physics,user-commands,scene-broadcaster,sensors(ogre2),imu,contact,forcetorque}-system`.
  No `ignition`/`ign` string is left in worlds or models (`grep -rniI ign worlds/roboterrain models/roboterrain` is empty).
* Physics: DART with `<collision_detector>bullet</collision_detector>` (FCL falls through meshes; ODE was used first, but its contact checker let the wheels sink into meshes; switched 11 Dec, see masqiller_tests/REPORT.md §13.5), step
  **0.002 s**, real_time_factor 1 in all four (upstream: maze 0.003, inspection 0.005, rubicon/island default 0.001).
  The rig rests and drives stably at 0.002 s in every world.
* Classic/Fortress leftovers removed: `<state>`, `<gui>`, `__default__` plugins, link-level `<static>`,
  `<material>` inside a `<collision>` (maze wall4), empty `frame=''`. Maze ground `<plane>` collision -> 0.5 m
  slab with its top at z = 0 (DART). Geometry, poses, colours, lights and scenes otherwise unchanged
  (Rubicon keeps the upstream look: ambient 0.4 + sky, no sun).
* Fuel `<include>`s (Rubicon, Null Island, Coast Water) are expanded inline from the previous port
  (`~/ros2_ws_archive/2026-12-10/swerve_roboterrain`), assets copied to `models/roboterrain/` and referenced as
  `model://rubicon/...`, `model://null_island/...`, `model://coast_water/...`, `model://inspection/...`,
  `model://actor/...` (the launch puts `<share>/models/roboterrain` on `GZ_SIM_RESOURCE_PATH`).
  Null Island sand textures and the inspection bake texture are downscaled; meshes unchanged.
* Actors: upstream spawned them at run time (`dynamic_obstacles/spawn.py` / `spawn_float.py`). They are
  baked into the worlds with the same processing (z + 1 m, 1 m/s, mirrored return for `linear`/`diag`,
  straight return for the triangles, 0.1 s corner turns). The recorded inspection paths (1450-1870 points,
  mostly duplicates 1-2 cm apart, which made the upstream timing non-monotonic) are thinned to 0.5 m waypoint
  spacing (max deviation from the recorded path 0.22 m). Actors are visual only in gz-sim (no collision), as upstream.
* `actor_pos_publisher` -> `src/roboterrain/actor_pose_publisher.cc`, a gz-sim 10 system
  (`gz::sim::System` + `ISystemConfigure` + `ISystemPostUpdate`, `GZ_ADD_PLUGIN`), library
  `gz-sim-rt-actor-pose-publisher-system`, name `gz::sim::systems::ActorPosePublisher`. Same SDF
  parameters (`<actor_name>`, `<topic>`, `<rate_hz>`, default 30 Hz sim time) and topics
  (`/<actor>/pose`, `gz.msgs.Pose`, bridged to `geometry_msgs/msg/Pose`). Fix: upstream read
  `Actor::WorldPose()`, which in gz-sim stays at the trajectory origin for scripted trajectories; the port
  evaluates the `<script>` itself (same timing rules as gz-sim's renderer, linear/slerp between waypoints).

## Run

```bash
cd ~/ros2_ws && colcon build --packages-select swerve_sim_env && source install/setup.bash
ros2 launch swerve_sim_env sim.launch.py world:=rt_maze                 # GUI
ros2 launch swerve_sim_env sim.launch.py world:=rt_island gui:=false metrics:=true
ros2 topic echo /linear_actor/pose    # rt_inspection actors
```

## Measured (headless, rig + ros2_control + bridge + metrics collector, actors on)

Through `ros2 launch swerve_sim_env sim.launch.py world:=<key> gui:=false metrics:=true` (2026-12-10,
RTX 3050, `--headless-rendering`; the rig renders 2 gpu_lidars + a camera), step 0.002 s.
RTF = sim time / wall time over 60 s of sim time (48 s at rest + 10 s drive at 0.4 m/s + 2 s stop).
"Own harness" = same stack started by hand (xacro/create/spawner) before the shared launch existed.

| World | RTF via launch | RTF own harness | 10 s drive | max tilt | rest pose | actor topics |
|-------|----------------|-----------------|------------|----------|-----------|--------------|
| rt_maze | 0.990 / 0.993 | 0.997, 0.999 | 4.00 m | 3 deg | flat | - |
| rt_inspection | 0.988 / 0.994 | 0.998, 0.999 | 4.00 m | 10.5 deg | 8 deg roll (uneven site mesh) | 3 x 30 Hz |
| rt_rubicon | 0.884 (first run after reboot), 0.929, 0.969, 0.977 | 0.981, 0.994, 0.996 | 3.75-3.79 m | 13-16 deg | 9 deg pitch | - |
| rt_island | 0.988 | 0.993, 0.999 | 3.99 m | 3 deg | flat | 3 x 30 Hz |

All four: 4/4 controllers active (joint_state_broadcaster, steering, drive, scissor), no error lines in the
gz/launch log (only the rig's `swerve_kinematics.py` prints a traceback when Ctrl-C'd), no tipping,
`/scan` 10 Hz, `/imu` 100 Hz, collector starts, logs and exits cleanly.
Rubicon is the only world near the 0.95 limit: it has the heaviest collision set (240 mesh/cylinder colliders
+ heightmap; physics alone ran at 2.4x real time at 1 ms in the previous port) and a 189 MB visual mesh that
the rig's three rendering sensors redraw, so it drops below 0.95 when the machine is busy or the page cache is
cold. Reducing it further would mean simplifying the Fuel model's colliders or visuals (changes the world), so it
was left as is. The inspection actors used to cost a lot (previous port: RTF 0.28 with ~10,000-waypoint
trajectories); thinning the waypoints fixed that.

Renders: `media/roboterrain/rt_{maze,inspection,rubicon,island}.png` (oblique, 1280x720, headless ogre2).

## Metrics: `scripts/roboterrain/rt_metrics_collector.py`

One node replacing upstream `rover_metrics` (`metrics_node.py`, `nav2_lidar_metrics_collector.py`,
`{inspect,island}_metrics_collector.py`) and the episode logic of `metrics_analyzer`. Started by the launch with
`metrics:=true` (parameter `world:=rt_*`); per-world goals/actors in `config/roboterrain/metrics.yaml`.
Writes `~/swerve_metrics/roboterrain/<world>_<stamp>_{steps,episodes,summary}.csv`.

* Pose: `/ground_truth/odom` (world frame, the rig's OdometryPublisher, bridged) by default;
  `pose_source:=odom` uses `/odom` (swerve_kinematics) + the spawn pose from `worlds.yaml`.
* Episodes as upstream: a random goal (upstream ranges for inspect/island, fixed free-point lists for maze and
  Rubicon) is published on `/goal_pose` (`goal_frame` odom by default); success within 0.3 m, failure on
  207 s timeout or flip (|roll| or |pitch| > 1.48 rad), then respawn via `gz service /world/<w>/set_pose`
  (`respawn_on_fail`). Goals reached < 5 s after issue are invalid (upstream success-rate calculator).
* **SR** = succeeded / (succeeded + failed). **MTT** = mean duration of successful episodes.
  **TR** (traverse rate) = mean over successful episodes of straight-line start-goal distance / duration
  (upstream names TR but never defines it in code; this is our definition). **TC** = upstream definition:
  number of `/scan` messages with min range < 0.2 m, plus rising-edge `collision_events` and chassis
  `body_contact_events` from `/contact/body` (gz contact sensor). **VORT** = mean ground-truth speed while
  |IMU accel| > 15 m/s^2 (upstream threshold; note the IMU includes gravity, so this fires only on impacts).
  Per-second rows also have actor distances and `dmin` (upstream nav2 collector columns).
* Honest limits: nothing in this package navigates; without Nav2 (pending) every episode times out, so SR/MTT/TR
  stay `nan` until something drives to `/goal_pose`. TC relies on the rig's `/scan` (it sees the ground on
  slopes > ~10 deg and would then count false collisions, as upstream would). Upstream also used `/rover/pose_array`
  (a custom pose bridge) and Nav2 action status; we use ground-truth odometry and distance-to-goal only.

## Licences (`third_party/roboterrain/`)

RoboTerrain world files, actor trajectories, actor publisher and metrics code: Apache-2.0 (Jack Vice).
Inspection site mesh/textures: Clearpath Robotics `cpr_inspection_gazebo`, BSD-3-Clause.
Rubicon, Null Island, Coast Water (OpenRobotics) and the walking actor mesh (Mingfei): Gazebo Fuel,
CC-BY-4.0, attribution and list of modifications in `NOTICE-Fuel-CC-BY-4.0.txt`.
