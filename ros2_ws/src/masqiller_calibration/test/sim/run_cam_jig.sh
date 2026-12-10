#!/bin/bash
# run_cam_jig.sh [session_dir]: intrinsics of the simulated D435i colour (pinhole) and IMX219 160 deg (equidistant
# fisheye, gz wideanglecamera) cameras from 40 checkerboard poses each.
TAG=camjig; source "$(dirname "$0")/common.sh"; export GZ_PARTITION=calib_$TAG
S=${1:-$HOME/swerve_metrics/calibration/sessions/camera_jig}; mkdir -p $S
trap cleanup EXIT
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
ros_env
start_bg gz_$TAG gz sim -r -s --headless-rendering $PKG/worlds/calib_camera_jig.sdf
GZP=$(echo $PIDS | awk '{print $NF}')
wait_world camera_jig $GZP || { echo "world did not start"; exit 1; }
start_bg bridge_$TAG ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /jig/cam_pin/image@sensor_msgs/msg/Image[gz.msgs.Image /jig/cam_pin/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /jig/cam_fish/image@sensor_msgs/msg/Image[gz.msgs.Image
sleep 5
timeout 120 ros2 topic echo --once /jig/cam_pin/camera_info > $S/pin_gz_camera_info.txt 2>&1
for cam in pin fish; do
  timeout 1500 python3 $PKG/scripts/calib_camera_intrinsics.py capture --session $S --name $cam --topic /jig/cam_$cam/image \
    --count 40 --poses 45 --min-move 0.0 --settle 1.0 --pose-cmd "python3 $T/jig_board.py $cam {i}" --sim-time
done
