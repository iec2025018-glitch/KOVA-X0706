# masqiller_description

URDF, meshes, Gazebo Harmonic simulation and a swerve driver for the masqiller 4-wheel swerve rover.
The package is generated from the Fusion 360 design `seee1_v4_fixed (~recovered)` (export of 10 Dec 2026).
Masses and inertias come from Fusion's own physical properties: the total is 14.957 kg, matching the CAD.

Targets: ROS 2 Jazzy, Gazebo Harmonic (`ros_gz`, `gz_ros2_control`).

## Build

```bash
cd ~/ros2_ws/src && cp -r /path/to/masqiller_description .
cd ~/ros2_ws && rosdep install --from-paths src -y --ignore-src
colcon build --packages-select masqiller_description && source install/setup.bash
```

## Run

| What | Command |
|---|---|
| RViz with joint sliders | `ros2 launch masqiller_description display.launch.py` |
| Gazebo, robot on the floor | `ros2 launch masqiller_description gazebo.launch.py` |
| Gazebo, robot on the 250 mm platform (cliff test) | `ros2 launch masqiller_description gazebo.launch.py on_platform:=true` |
| Drive | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` (use the holonomic keys, shift + letter) |
| Ride height 60 mm | `ros2 topic pub --once /ride_height std_msgs/msg/Float64 "{data: 0.06}"` |
| Widen the track 80 mm per side | `ros2 topic pub --once /track_width_offset std_msgs/msg/Float64 "{data: 0.08}"` |

## Frames (REP-103: x forward, y left, z up)

* `base_footprint`: on the ground under the robot centre when every lift joint is 0. It is fixed to the body, so at lift h it sits h above the ground.
* `base_link`: 120 mm above `base_footprint`. This link carries the chassis, battery tray, LiDAR, camera yoke and E-stop.
* `lidar_link`: Unitree L2 body centre.
* `camera_link`: front face of the D435i, pitched 30 deg down (v2 default; was 15 deg). `camera_optical_frame` is z forward.
* `imu_link`
* `tof_{fl,fr,bl,br}_side_link` (added 2 Jan 2027, change 66): side-drop VL53L1X on the arm ends, 65 deg down and outwards; `camera_front_link`: level front camera for object recognition
* `tof_{fl,fr,bl,br}_{obstacle,cliff}_link`: VL53L1X boards in the corner pods. The x axis is the beam direction: the obstacle beam points 15 deg down and the cliff beam 60 deg down, both diagonally outward.

## Joints

| Joint | Type | Range | Notes |
|---|---|---|---|
| `width_left_joint` | prismatic | -0.120 .. +0.108 m | Arm outward travel. The track is 0.476 m at 0, from 0.236 to 0.692 m. |
| `width_right_joint` | prismatic | same | Mimics the left joint. With `sim:=true` it is independent and both are commanded together. |
| `*_width_stage{1,2,3,5,6}_joint` | prismatic, mimic | k/4 of the arm travel | Six-stage belt cascade (stage k moves k x stage 1). |
| `{front,rear}_{left,right}_lift_joint` | prismatic | 0 .. 0.080 m | Positive = body up. NEMA17 + T8x2 lead screw per corner. |
| `*_steer_joint` | revolute | +/-90 deg | NEMA17 through a 5:1 reduction in firmware and sim since 1 Jan 2027 (the CAD still shows the 3:1 gear: no 80-tooth pulley or bracket is modelled yet; 2 Jan: pulley and motor-slot parts now in `meshes/cad_new/steer5_*`, not fitted). 0 = wheel rolls along +x. |
| `*_suspension_joint` | prismatic | -25 .. +9.5 mm | Positive = wheel moves up (bump). |
| `*_upper_arm_joint`, `*_lower_arm_joint` | revolute, mimic | | Visual 4-bar arms that follow the suspension (about 1/0.055 rad/m). |
| `*_wheel_joint` | continuous | | 80 x 30 mm wheel, radius 0.040 m. Positive = forward. |

## How the CAD was simplified (read before trusting the dynamics)

1. **Suspension.** The real parallelogram 4-bar and coil-over form closed loops, which URDF cannot express. The wheel carrier slides on a vertical prismatic joint instead, with the equivalent wheel rate 11 N/mm / 2.4^2 = 1910 N/m. The CAD arc would also move the wheel about 6 mm fore-aft at full droop. The spring preload (`springReference` -19 mm) makes the robot sit at the CAD pose under its own weight. A payload compresses it further: 6 kg adds about 8 mm per corner, close to the 9.5 mm bump stop.
2. **Joint springs.** If your gz-physics build ignores `springStiffness`, launch with `rigid_suspension:=true`.
3. **Passive linkages are fixed to their stage:** the perimeter arms and tips, the hex followers, the belt pulleys and idlers, and the passive retained guides. Their small rotations, under 3 deg, are not modelled. The lead screws, steering pinions and drive motors are merged into the link they ride on.
4. **Collisions are primitives.** A box for the chassis, a box for the tray, a box per lift carriage and a cylinder per wheel. Visuals use the full CAD meshes.
5. **Sensors.**
   * The LiDAR is modelled as a 360 x 96 deg, 30 m 3D LiDAR, and the D435i as a 640x480 RGB-D camera with an 87 deg field of view. Check both against the datasheets before tuning Nav2.
   * Each VL53L1X is a 5 x 5 ray grid over 27 deg with a 0.04–4 m range.
   * For 2D Nav2, convert `/lidar/points` with `pointcloud_to_laserscan`.

## Regenerating after a CAD change

1. In Fusion, export one STL per top-level occurrence into `meshes/visual/` (binary, mm, named `<occurrence>_1.stl`).
2. Export `massprops.json` and `transforms.json` into `tools/`, using the same scripts that made this package.
3. Run `python3 tools/gen.py`. It rewrites `urdf/masqiller.urdf.xacro` and `urdf/masqiller_gazebo.xacro`.

`urdf/masqiller.urdf` is a pre-expanded copy (`sim:=false`) for tools that cannot run xacro.
