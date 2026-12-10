# KOVA-X0706: masqiller rover simulation

High-fidelity simulation of the **masqiller** 4-wheel swerve rover (ROS 2 Lyrical + Gazebo Sim 10, DART physics).
The rover has a telescopic width (belt cascade), four lead-screw ride-height lifts (0–80 mm), a sprung 4-bar suspension,
a Unitree L2 lidar, a RealSense D435i, an IMU and 8 ToF sensors.

## Layout

| Folder | What |
|---|---|
| `ros2_ws/src/masqiller_description` | Robot model (URDF/xacro, meshes), controllers, levelling and stability-guard nodes |
| `ros2_ws/src/swerve_sim_env` | Worlds (Yosemite 1:1, RoboTerrain suite), launch files, motor / grip / sensor-noise models |
| `ros2_ws/src/masqiller_navigation`, `terrain_costmap` | Navigation stack and terrain costmap |
| `ros2_ws/src/masqiller_hardware`, `masqiller_bringup` | ros2_control hardware plugin (with mock) and real-robot bring-up |
| `ros2_ws/src/swerve_test_rig` | Small test rig used by the RoboTerrain suite |
| `tests/masqiller_tests` | Test scripts, results and `REPORT.md` |
| `docs/` | Research plan and status report (PDF), literature check, progress log |
| `ros2_ws/src/swerve_sim_env/docs/ROADMAP.md` | Gates and pass criteria |

## Build

```bash
./fetch_assets.sh rubicon        # large mesh not kept in git; add `yosemite` to rebuild the Yosemite world
cd ros2_ws && source /opt/ros/lyrical/setup.bash
colcon build --symlink-install && source install/setup.bash
```

## Not in git

- `swerve_sim_env/models/yosemite_real`, `swerve_sim_env/data`: generated from public USGS/USDA data by
  `scripts/yosemite_real/fetch_yosemite_terrain.py` (`./fetch_assets.sh yosemite`).
- `yosemite_core` (the fast cropped world: the 1.2 x 1.2 km box with meadows, forest and the Merced river) is generated
  from it by `scripts/yosemite_real/build_yosemite_core.py`; `./fetch_assets.sh yosemite` runs both. The world file
  `worlds/yosemite_real/yosemite_core.sdf` is in git; its collision meshes are rebuilt locally.
- `models/roboterrain/rubicon/meshes/rubicon.dae`: Gazebo Fuel asset (`./fetch_assets.sh rubicon`).

## Licences

Our own code and docs: Apache License 2.0 (see `LICENSE`), as declared in the package.xml files.

`ros2_ws/src/terrain_costmap` is adapted from [nav2-terrain-aware-sim](https://github.com/janmesh-p/nav2-terrain-aware-sim)
by Janmesh Patel (Apache-2.0; original licence and maintainer kept in that package).

Third-party assets keep their own licences; see `ros2_ws/src/swerve_sim_env/third_party/roboterrain/`
(RoboTerrain Apache-2.0, Clearpath BSD-3-Clause, Gazebo Fuel CC-BY-4.0). Yosemite data: USGS / USDA public domain,
ERA5 via Open-Meteo CC-BY-4.0.
