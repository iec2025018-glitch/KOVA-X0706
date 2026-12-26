# Kerb climb as a ROS 2 node

**Read this first (26 December):** the CAD wheel fork has a side plate 13 mm above the ground that none of these tests had
(found in `docs/SIM_CHECK_REPORT_20261226.md`). With it solid, the final climb code got **0 of 6 on a 40 mm kerb in Gazebo** (`wheel 1 not high enough`), but 35 of 40
in MuJoCo (37 of 40 without it). Why the two differ is not known yet. Until the real part is measured, do not rely on the kerb results below.

`masqiller_kerb_climb` connects the kerb climb in `../sensor_climb/climb_core.py` to the rover's ROS 2 topics. It does nothing until it gets a request.
None of the existing packages is changed.

**It has never run on the real rover or in your full Gazebo stack.** See "What was tested".

## Install

The branch must also contain `partner_work/sensor_climb/` (pull request 6), because the build copies `climb_core.py` and `params.json` from there.

    cd <repo>/ros2_ws
    colcon build --base-paths src ../partner_work/ros2_climb --packages-select masqiller_kerb_climb
    source install/setup.bash

After every change to `climb_core.py`, build again: the node uses the installed copy.

## Start

1. Start the rover as usual, with this variable set in the terminal that starts `swerve_driver.py`. Without it the driver ignores direct wheel commands:

       export MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd

2. Start the lift arbiter: `ros2 launch masqiller_reconfig reconfig.launch.py`
3. Start this node:

       ros2 launch masqiller_kerb_climb kerb_climb.launch.py                                                   # Gazebo
       ros2 launch masqiller_kerb_climb kerb_climb.launch.py sim:=false depth_info_topic:=/camera/camera_info  # real rover

4. Its log must show the camera about 0.5 m up and looking 30 deg down. If it shows 15 deg, the old sensor mount is loaded; the climb was never tested with that.
5. Put the rover on level ground, 0.6 to 1.4 m in front of the kerb and facing it. Stop navigation and the mission tree. Then:

       ros2 topic pub --once /kerb_climb/request std_msgs/msg/String "{data: '{\"start\": true, \"steps\": 1}'}"
       ros2 topic echo /kerb_climb/status

| Request | Effect |
|---|---|
| `{"start": true, "steps": 1}` | climb; `steps` is the number of steps in a row |
| `{"cancel": true}` | stop now |
| `{"release": true}` | after a failure half way up: let the leveler move the lifts again |

## When it stops

Tilt over 28 deg, joint or IMU data older than 0.5 s, depth pictures older than 1 s while it still needs them, battery cut, `/hard_stop`, kerb over 45 mm, 400 s per
step, cancel, or the climb method giving up.

- **Before the first wheel is lifted, or after success:** wheels to 0 and control goes back. The driver returns to `/cmd_vel` after 0.2 s and the arbiter to the leveler.
- **Half way up:** state `holding`. Wheels are 0 and the lifts stay where they are, because levelling the body with a wheel on the edge could tip it.
  Hold the rover, then send `release`. **The lifts move when you do.**
- **If the node itself dies half way up,** nothing holds the lifts: the driver stops the wheels after 0.2 s and the leveler takes the lifts after 1 s.

## What it reads and writes

| Topic | Use |
|---|---|
| `/rl_skill/module_cmd` | out, 20 Hz: 14 values, steering, wheels, lifts, width |
| `/reconfig/corner_override` | out, 20 Hz: lift heights for `lift_arbiter.py` |
| `/kerb_climb/status` | out, 5 Hz, JSON |
| `/joint_states`, `/imu/data` | in, always |
| `/camera/depth/image_raw` and its camera_info | in, only during a climb |
| `/robot_description` | in: where the camera is |
| `/battery_state`, `/motor_model/state`, `/hard_stop`, `/rl_skill/status` | in: reasons to stop or not to start |

It uses the same direct-wheel topic as `rl_skill_runner.py`, so it refuses to start while an RL skill runs. Do not start an RL skill during a climb either; nothing prevents that.

## Please check these; I could not confirm them from the code

1. **Depth pictures arrive.** On the rover `frame_relay` sends them "best effort". On our laptop only 14 of 40 full-size pictures arrived that way. Run
   `ros2 topic hz /camera/depth/image_raw`; it must be steady. If not, raise `net.core.rmem_max` and `net.core.rmem_default`.
2. **Camera view.** The real D435i depth is aligned to the colour picture, about 69 deg wide. All our tests used 87 deg.
3. **`/imu/data` has an orientation on the real rover.** If not, add `imu_topic:=/imu/attitude_fused` or `/imu/data_filtered`.
4. **`/joint_states` has the four suspension positions on the real rover.** Without them the node refuses, with "no joints data (missing ...)".
5. **Wheel positions keep counting** and do not wrap at one turn. If they wrap, set the parameter `wheel_from` to `velocity`.
6. **The lifts reach their targets at about 12 mm/s while carrying the rover.**
7. **Obstacle stops.** The collision monitor, cliff and obstacle sensors may see the kerb as an obstacle and stop the wheels. The node only hears `/hard_stop`; with any other stop the
   wheels stand still while it believes it is driving.
   Near the kerb it may then take this for a wheel touching the edge (driven wheels still for 2 s).
8. **Width.** `reconfig_policy.py` also writes the width, and may pull against the climb.
9. **`stability_guard` does not see these commands.** The only tilt limit during a climb is the 28 deg in this node.

## Order for the first tests

1. Gazebo with your full stack: one 40 mm kerb.
2. Rover on a stand, wheels free: start, then cancel. Unplug the camera, and separately stop the IMU: it must stop each time.
3. On the ground without a kerb: it must end with "no kerb seen".
4. A 20 mm board, then 40 mm, with one person holding the rover and one at the stop switch.

## What was tested

On a laptop, with ROS 2 Lyrical and a MuJoCo rover in place of Gazebo and the real rover. A copy of your `swerve_driver.py` and `lift_arbiter.py` ran unchanged between the
node and the simulator.

| Test | Result |
|---|---|
| Whole climb through ROS, 40 mm kerb | **5 of 5 really on top** (start positions 1 to 5), 3.4 to 5.4 minutes each, control handed back |
| Refuses to start without the driver or without the arbiter | yes |
| Silent before a request; cancel; camera, IMU or joints lost | stops and hands back every time |
| IMU lost while a wheel is in the air | wheels 0, lifts frozen, new start refused, `release` works |
| Conversion code without ROS | 21 unit tests pass |

The full climbs show that the connection works, not how often a climb succeeds. For that, the same conversion code and climb method ran without ROS on 22 start positions
with a 40 mm kerb: **18 of 22 really on top**. In the other 4 it stopped and reported failure (2 over the tilt limit, 1 wheel not high enough, 1 wheel not placed).
**Expect about one failed climb in five.** Positions 2 and 5 failed here but passed through ROS, so small timing differences decide some climbs. Earlier single runs, before the last changes to the climb method: 20 mm climbed, two 40 mm steps climbed, 60 mm refused,
flat ground ended with "no kerb seen".

**Never run:** the real rover, your Gazebo world, the full launch files, the leveler, the reconfiguration policy, navigation, and the real D435i.
Battery cut and `/hard_stop` were tested only in the unit tests.

## Run the tests again

    cd masqiller_kerb_climb/test
    python3 test_bridge.py                                                  # no ROS, no simulator
    <sim python> closed_loop_mujoco.py <dev_kit> 40 1                       # MuJoCo, no ROS
    ./ros_stack_test.sh <sim python> <dev_kit> <path>/swerve_driver.py <path>/lift_arbiter.py 1 stops
    ./ros_stack_test.sh ... 1 hold        and        ./ros_stack_test.sh ... 1 climb

`<sim python>` is a Python with MuJoCo; it can be a different one from the ROS Python. `<dev_kit>` is the training kit folder.
