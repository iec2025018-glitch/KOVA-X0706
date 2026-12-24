#!/bin/bash
# run_robot.sh <tag> <truth.yaml> <session_dir> [steps] [spawn x y yaw]
# ONE headless calib_room world (one pass through sim_gate) holding the perturbed robot (MASQILLER_CALIBRATION=
# <truth.yaml>) plus the bench jigs (IMU cube, pinhole + fisheye cameras, board at x = 20 m); domain 26,
# GZ_PARTITION=calib_<tag>.  Runs robot_session.py <session_dir> <steps>.
TAG=${1:-robot}; TRUTH=${2:-$(dirname "$0")/truth.yaml}; S=${3:-$HOME/swerve_metrics/calibration/sessions/robot}
STEPS=${4:-imubench,intrinsics,square,camera,crab,tilt,steer,wheel,width}; X=${5:-0.0}; Y=${6:-}; YAW=${7:-0.0}
source "$(dirname "$0")/common.sh"; export GZ_PARTITION=${CALIB_GZ_PARTITION:-calib_$TAG}
# default spawn y = make_worlds.py SPAWN (boards are placed relative to it)
[ -n "$Y" ] || Y=$(python3 -c "import yaml; print(yaml.safe_load(open('$PKG/worlds/calib_room_targets.yaml'))['boards']['spawn'][1])")
TRUTH=$(cd "$(dirname "$TRUTH")" && pwd)/$(basename "$TRUTH"); mkdir -p $S
trap cleanup EXIT
unset MASQILLER_LIDAR MASQILLER_IMU_CONFIG MASQILLER_SENSOR_MOUNT MASQILLER_CAMERA_REAR MASQILLER_ELECTRONICS
export MASQILLER_LIDAR=2d   # the calibration tools use the RPLIDAR /scan + laser_link (sim default = inverted L2 since 24 Dec)
export MASQILLER_CALIBRATION=$TRUTH
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
ros_env
echo "$(date +%T) start $TAG truth=$TRUTH session=$S steps=$STEPS"
start_bg gz_$TAG gz sim -r -s --headless-rendering $PKG/worlds/calib_room.sdf
GZP=$(echo $PIDS | awk '{print $NF}')
wait_world calib_room $GZP || { echo "world did not start"; exit 1; }
start_bg clock_$TAG ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
start_bg spawn_$TAG ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=calib_room x:=$X y:=$Y z:=0.12 yaw:=$YAW \
  cascade:=stages drop_sensors:=tof
end=$((SECONDS+400)); until [ $(grep -c "Configured and activated" $L/spawn_$TAG.log) -ge 5 ] || [ $SECONDS -gt $end ]; do sleep 3; done
echo "$(date +%T) controllers active: $(grep -c 'Configured and activated' $L/spawn_$TAG.log)"
start_bg truth_$TAG python3 $T/truth_node.py calib_room masqiller
start_bg perturb_$TAG python3 $T/imu_perturb.py $TRUTH /imu /calib_sim/imu
start_bg jigbridge_$TAG ros2 run ros_gz_bridge parameter_bridge \
  /jig/imu/a@sensor_msgs/msg/Imu[gz.msgs.IMU /jig/imu/b@sensor_msgs/msg/Imu[gz.msgs.IMU /jig/imu/c@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /jig/cam_pin/image@sensor_msgs/msg/Image[gz.msgs.Image /jig/cam_pin/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /jig/cam_fish/image@sensor_msgs/msg/Image[gz.msgs.Image
start_bg jigperturb_$TAG python3 $T/imu_perturb.py $TRUTH /jig/imu /calib_sim/jig
start_bg belt_$TAG python3 $T/belt_plant_sim.py $TRUTH
sleep 5
timeout 9000 python3 $H/robot_session.py $S $STEPS
rc=$?
grep -i -E "error|exception" $L/spawn_$TAG.log | grep -v -i "warn" | head -5
echo "$(date +%T) done $TAG rc=$rc"; exit $rc
