#!/bin/bash
# run_imu_jig.sh [session_dir]: 6-position bench calibration of the 3 BMI088 on the simulated cube jig (truth.yaml).
TAG=imujig; source "$(dirname "$0")/common.sh"; export GZ_PARTITION=calib_$TAG
S=${1:-$HOME/swerve_metrics/calibration/sessions/imu_bench}; mkdir -p $S
trap cleanup EXIT
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
ros_env
start_bg gz_$TAG gz sim -r -s $PKG/worlds/calib_imu_jig.sdf
GZP=$(echo $PIDS | awk '{print $NF}')
wait_world imu_jig $GZP || { echo "world did not start"; exit 1; }
start_bg bridge_$TAG ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /jig/imu/a@sensor_msgs/msg/Imu[gz.msgs.IMU /jig/imu/b@sensor_msgs/msg/Imu[gz.msgs.IMU /jig/imu/c@sensor_msgs/msg/Imu[gz.msgs.IMU
start_bg perturb_$TAG python3 $T/imu_perturb.py $H/truth.yaml /jig/imu /calib_sim/imu
sleep 5
python3 $PKG/scripts/calib_imu.py bench-run --session $S --sim-time --duration 20 --settle 3 \
  --imu-topics a=/calib_sim/imu/a/data,b=/calib_sim/imu/b/data,c=/calib_sim/imu/c/data \
  --jig-cmd "python3 $T/gz_set_pose.py imu_jig imu_jig --face {pose}"
python3 $PKG/scripts/calib_imu.py bench-solve --session $S --out $S/imu_bench.yaml
