# masqiller real-robot bring-up ladder (workflow Phase 9, roadmap Stage F)

Never skip a step. Each step has a pass condition; if it fails, go back one step. Record every real run with
`ros2 bag record -s mcap -a -o <step>_<date>` so it can be replayed against the sim.

Terminal setup for every step: `source ~/ros2_ws/install/setup.bash`. Use one fixed `ROS_DOMAIN_ID` for the robot
(and a different one on any machine running a simulation at the same time).

## 0. Before the robot is powered

### 0.1 Install and build (once)

```bash
# drivers from apt (not installed yet on this laptop)
sudo apt install ros-lyrical-realsense2-camera ros-lyrical-bno055 ros-lyrical-pointcloud-to-laserscan \
                 ros-lyrical-imu-filter-madgwick ros-lyrical-plotjuggler-ros
# Unitree L2 driver (source only): build it in the workspace, nothing else to change
cd ~/ros2_ws/src && git clone https://github.com/unitreerobotics/unilidar_sdk2.git
#   the ROS 2 package is unilidar_sdk2/unitree_lidar_ros2; check its launch/launch.py parameter names against
#   masqiller_bringup/config/sensors/lidar_l2.yaml
cd ~/ros2_ws && colcon build --packages-select unitree_lidar_ros2
# micro-ROS agent (not packaged for Lyrical): separate workspace
mkdir -p ~/uros_ws/src && cd ~/uros_ws/src
git clone -b rolling https://github.com/micro-ROS/micro_ros_setup.git
cd ~/uros_ws && rosdep install --from-paths src -y --ignore-src && colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
#   (or: docker, `tof_microros.launch.py agent:=docker` uses microros/micro-ros-agent:rolling)
# this repository
cd ~/ros2_ws && colcon build --packages-select masqiller_hardware masqiller_bringup
```

`rolling` branches are the closest to Lyrical; if they do not build, pin the micro-ROS tag that matches the
installed rclc/rmw versions. The ESP32 sensor-board firmware must use a micro-ROS library built for the same distro
family as the agent.

### 0.2 Hardware checks

- udev rules for `/dev/masq_drive`, `/dev/masq_steer`, `/dev/masq_lift`, `/dev/masq_sensors`, `/dev/masq_imu`
  (`masqiller_hardware/README.md`); L2 on Ethernet with the computer at 192.168.1.2/24 (or serial, `initialize_type: 1`).
- Firmware flashed (`masqiller_hardware/firmware/`): each board answers PING (`ros2_control_node` logs
  `Board ...: protocol v1 firmware x.y, n axes`).
- **The E-stop opens the motor power contactor in hardware**, independent of any software. Test with a
  multimeter before connecting motors. Each board's ESTOP_SENSE input reads the loop.
- 3S battery charged; board brown-out threshold 10.5 V.
- Measure and enter in `config/hardware.yaml` everything marked MEASURE (encoder counts/rev of the actual JGB37
  variant, signs, width belt scale), and the sensor mounts in `docs/SENSOR_MOUNTS.md` section 7.

### 0.3 Mock run on the laptop (no hardware)

```bash
ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=true sensors:=false driver:=false
python3 ~/ros2_ws/src/masqiller_bringup/tools/mock_selftest.py      # 13/13 PASS expected
ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=true sensors:=false   # with driver + odometry
python3 ~/ros2_ws/src/masqiller_bringup/tools/mock_selftest.py      # 11/11 PASS expected
python3 ~/ros2_ws/src/masqiller_bringup/tools/check_interfaces.py   # compatible with the gz block
python3 ~/ros2_ws/src/masqiller_bringup/tools/check_shared_params.py
```

## 1. Wheels off the ground: joints, directions, limits, E-stop

Robot on blocks: every wheel free, lifts free to move 80 mm, steering free to swing +/-90 deg, width free to
travel its full range. One person on the E-stop for the whole step.

```bash
# T1: hardware plugin + controllers, no driver, no sensors
ros2 launch masqiller_bringup bringup.launch.py sim:=false sensors:=false driver:=false
# T2: status
ros2 control list_hardware_components
ros2 control list_controllers                  # 5 controllers active
ros2 topic echo /diagnostics                   # homing: in progress lift -> steer -> done; links ok; vbat
ros2 topic hz /joint_states                    # 100 Hz
```

Pass list (tick each):

1. **Homing** on activation: all four lifts drive down onto their bottom switches, back off, zero; then each
   steering module finds its zero; `/diagnostics` shows `homing: done`. Wheels never turn during homing.
2. **Steering, one module at a time**, small angle first (positive = counter-clockwise seen from above):
   ```bash
   ros2 topic pub -r 10 /steering_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.3, 0.0, 0.0, 0.0]}"
   ```
   The FL wheel turns CCW (its front to the left), `/joint_states` FL steer -> 0.30. Repeat for FR, RL, RR, then
   `[1.6, 1.6, 1.6, 1.6]`: they stop at 1.545 rad (soft limit, 1.5 deg before the stop). Same for -1.6.
   Wrong direction -> flip that joint's sign in `hardware.yaml` (`joints.steer.signs`).
   Zero check: at 0 all four wheels must be parallel to the body within 0.5 deg (string line along both sides).
3. **Wheels, one at a time, slow**. The watchdog needs a continuous stream (>= 2 Hz):
   ```bash
   ros2 topic pub -r 20 /wheel_controller/commands std_msgs/msg/Float64MultiArray "{data: [2.0, 0.0, 0.0, 0.0]}"
   ```
   FL rolls forward (top of the tyre moves towards +x) at 2 rad/s; `/joint_states` velocity ~2.0 and position
   increasing. Stop the publisher (Ctrl-C): the wheel stops within 0.5 s (watchdog). Repeat per wheel; flip
   `joints.wheel.signs` for a wrong direction. Encoder check: mark the tyre, command 1 rad/s for 6.28 s, it must
   turn one revolution (+/-5 %), else fix `joints.wheel.scale` (counts/rev / 2 pi).
4. **Lifts** (12 mm/s):
   ```bash
   ros2 topic pub --once -w 1 /lift_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.01, 0.01, 0.01, 0.01]}"
   ```
   All four carriages move 10 mm in the body-up direction (on blocks the legs extend downwards), then
   `[0.1, 0.1, 0.1, 0.1]`: they stop at 0.079 m. Measure 10 mm with calipers (+/-0.2 mm), else fix the scale.
5. **Width** (one belt motor):
   ```bash
   ros2 topic pub --once -w 1 /width_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.02, 0.02]}"
   ```
   Both arms move 20 mm outwards; `width_left_joint` = `width_right_joint`. Then `[0.2, 0.2]` -> stops at 0.105;
   `[-0.2, -0.2]` -> stops at -0.117. Measure the track (wheel centres) against 0.476 + 2 x width.
   Without a width switch the width must be at its CAD home (0) when the boards power up.
6. **E-stop, hardware**: wheels turning at 2 rad/s (step 3), press the mushroom: all motion stops, steppers
   unpowered, `/diagnostics` hw_estop true. Release while still publishing 2 rad/s: wheels stay still. Publish 0
   once, then 2 rad/s again: they restart (re-arm from zero).
7. **E-stop, software**:
   ```bash
   ros2 topic pub -w 1 --once /estop std_msgs/msg/Bool "{data: true}"     # engage
   ros2 topic pub -w 1 --once /estop std_msgs/msg/Bool "{data: false}"    # release
   ```
   Same behaviour as 6.
8. **Board watchdog**: wheels turning, unplug the drive board USB: the wheels stop within 0.5 s (board) and the
   plugin goes to ERROR after 1 s (`ros2 control list_hardware_components` shows it inactive). Restart T1.
9. **Driver on blocks**: restart T1 without `driver:=false`, then teleop at 20 % speed:
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.4
   ```
   Forward: all wheels at 0 deg, rolling forward. Strafe left (shift+J): all at +90 deg (soft limit 88.5 deg).
   Spin: wheels tangent to the circle. Release keys: everything stops within 0.5 s. `/odom` integrates
   (ros2 topic echo /odom). Ride height and width: `ros2 topic pub --once -w 1 /ride_height std_msgs/msg/Float64 "{data: 0.04}"`,
   `ros2 topic pub --once -w 1 /track_width_offset std_msgs/msg/Float64 "{data: 0.05}"`.

## 2. On the floor, teleop only

Tethered or a person at the E-stop, open area, 20 % speed (0.12 m/s), no sensors needed yet.

```bash
ros2 launch masqiller_bringup bringup.launch.py sim:=false sensors:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5
```

Pass: drives straight 2 m with < 5 cm lateral drift (wrong steering zero is the usual cause of drift); spins in
place; strafes; stops on key release; E-stop works under load; lifts raise the loaded body (12 mm/s, no stall);
width changes while standing still without wheel scrub. Do the 2 m square and compare `/odom` with tape marks
(Phase 8 item 4).

## 3. Teleop with the sensors on

```bash
ros2 launch masqiller_bringup bringup.launch.py sim:=false
rviz2 -d $(ros2 pkg prefix masqiller_description)/share/masqiller_description/rviz/masqiller.rviz
```

Check, per sensor (same topics and frames as the sim):

| Topic | Rate | Frame | Check |
|---|---|---|---|
| `/lidar/points` | ~10 Hz | lidar_link | walls straight and level in RViz with fixed frame base_link; the camera cradle shadow ahead (SENSOR_MOUNTS P1) |
| `/camera/image_raw`, `/camera/camera_info` | 30 Hz | camera_optical_frame | image upright; floor 0.7 m ahead at the image bottom |
| `/camera/depth/image_raw` | 30 Hz | camera_optical_frame | 32FC1 metres like the sim; floor plane level after TF (camera pitch M6) |
| `/camera/points` | 30 Hz | camera_optical_frame | overlaps `/lidar/points` on walls within 2 cm |
| `/imu/data` | 100 Hz | imu_link | at rest roll/pitch ~0; tilt the robot nose-down: pitch positive. BNO055: its linear_acceleration has gravity REMOVED (~0 at rest), the raw accel is `/imu/data_raw` (z +9.81 at rest) |
| `/tof/*_cliff` | ~40 Hz | tof_*_cliff_link | 0.219 m on flat floor at lift 0, 0.311 m at lift 80 mm |
| `/tof/*_obstacle` | ~30 Hz | tof_*_obstacle_link | note the floor reading (SENSOR_MOUNTS P3) |
| `/odom` | 50 Hz | odom -> base_footprint | |

```bash
ros2 topic hz /lidar/points /imu/data /camera/image_raw /tof/fl_cliff
ros2 run tf2_tools view_frames      # one tree: odom -> base_footprint -> base_link -> sensors; no extra camera tree
```

Then convert the L2 cloud to `/scan` the same way as in sim (pointcloud_to_laserscan, Stage B2) and check it in
RViz against the room.

### 3.1 Calibration files (masqiller_calibration, docs/CALIBRATION.md)

`calib_merge.py` writes three files. Pass them to the bring-up:

```bash
export MASQILLER_CALIBRATION=~/calib/<date>/out/masqiller_calibration.yaml        # URDF joint overrides
export MASQILLER_CALIBRATION_PARAMS=~/calib/<date>/out/calibration_params.yaml    # imu_complementary acc_bias
ros2 launch masqiller_bringup bringup.launch.py sim:=false \
    calibration_params:=~/calib/<date>/out/calibration_params.yaml \
    hardware_params:=~/calib/<date>/out/hardware_calibrated.yaml imu_filter:=true
```

* `calibration_params:=` goes to swerve_driver and swerve_odometry. With `imu_filter:=true` it also goes to
  `imu_complementary`, which publishes `/imu/data_filtered`.
* The filter's `acc_bias` is the accelerometer offset of the attitude IMU. It comes from `calib_imu_level.py`
  (CALIBRATION.md section 1c, two headings 180 deg apart on one spot) via `calib_merge.py --imu-level`. Without it, the
  offset reads as several degrees of tilt on level ground.
* With the BNO055 the filter reads `/imu/data_raw`, because the fused `/imu/data` has no gravity in its
  linear_acceleration. `imu_filter_topic:=` overrides this.
* `MASQILLER_CALIBRATION_PARAMS` covers an `imu_complementary` started any other way. It is ignored when
  `use_sim_time` is set.
* The filter logs the source of its `acc_bias` at start.
* The consumers use the filter output only with `attitude_source:=filtered` (or `MASQILLER_ATTITUDE_SOURCE=filtered`).
  Otherwise they read the BNO055 on-chip orientation on `/imu/data`.

## 4. Map the room with SLAM (Phase 5), at low speed

Same SLAM launch and parameters as in sim (only `use_sim_time:=false`). 0.15 m/s, slow turns. Pass: closed loop,
walls single-line, saved map.

## 5. Nav2: close goal, farther goals, obstacles, a kerb

Same Nav2 config as in sim; velocity smoother at the measured limits (Phase 8 items 2-3). Start with a 1 m goal,
then 5 m, then with boxes, then a 30-50 mm kerb. The person stays at the E-stop.

## 6. Cliff sensors

**Never a real drop first.** Robot on a table-height platform **surrounded by a barrier**, or a 5 cm step on the
floor. Drive towards the edge at 0.1 m/s in every direction (forward, back, both strafes, diagonals) and check that
the robot stops before any wheel leaves the edge. Repeat at lift 0 and lift 80 mm (the cliff range changes:
0.219 -> 0.311 m) and at the narrowest and widest track. Only then 0.2, 0.3 m/s. Do not exceed 0.35 m/s near
edges until the cliff stop bypasses the 0.6 m/s^2 ramp (SENSOR_MOUNTS P5).

## 7. Only then raise the speed limits

Raise `max_wheel_speed` / Nav2 limits in steps (0.2 -> 0.4 -> 0.6 m/s), repeating step 5 at each, with the
measured braking distances. Change the values in `config/masqiller_shared.yaml` only (one place), and keep the sim
defaults equal (`tools/check_shared_params.py`).

## Sim side of the same ladder

```bash
ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon robot:=false          # T1: the world first
ros2 launch masqiller_bringup bringup.launch.py sim:=true world_name:=challenge  # T2: the robot
```

Everything above from step 2 on works unchanged in sim (same topics, frames and controllers).
