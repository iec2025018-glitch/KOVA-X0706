#!/bin/bash
# run_robot.sh <tag> <truth.yaml> <session_dir> [steps] [spawn x y yaw]
# One headless calib_room world with the perturbed robot (MASQILLER_CALIBRATION=<truth.yaml>), domain 105,
# GZ_PARTITION=calib_<tag>; runs robot_session.py (or width_session.py when steps=width).
TAG=${1:-robot}; TRUTH=${2:-$(dirname "$0")/truth.yaml}; S=${3:-$HOME/swerve_metrics/calibration/sessions/robot}
STEPS=${4:-square,camera,crab,tilt,steer,wheel}; X=${5:-0.0}; Y=${6:-3.744}; YAW=${7:-0.0}
source "$(dirname "$0")/common.sh"; export GZ_PARTITION=calib_$TAG
TRUTH=$(cd "$(dirname "$TRUTH")" && pwd)/$(basename "$TRUTH"); mkdir -p $S
trap cleanup EXIT
unset MASQILLER_LIDAR MASQILLER_IMU_CONFIG MASQILLER_SENSOR_MOUNT MASQILLER_CAMERA_REAR MASQILLER_ELECTRONICS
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
if [ "$STEPS" = width ]; then
  start_bg belt_$TAG python3 $T/belt_plant_sim.py $TRUTH
  sleep 5
  timeout 3000 python3 $PKG/scripts/calib_width.py run --session $S --cmd-topic /calib_sim/width_cmd --values=-0.09:0.09:0.03 --sim-time
else
  sleep 5
  timeout 5400 python3 $H/robot_session.py $S $STEPS
fi
rc=$?
grep -i -E "error|exception" $L/spawn_$TAG.log | grep -v -i "warn" | head -5
echo "$(date +%T) done $TAG rc=$rc"; exit $rc
