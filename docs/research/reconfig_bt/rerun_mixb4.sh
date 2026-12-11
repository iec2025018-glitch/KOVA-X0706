#!/bin/bash
# 11 Dec 18:4x: reconfig mixed course redo (mixb3 was stopped by a late-acting SIGTERM at 18:39, rc 143). Post IMU-QoS fix.
cd $HOME/swerve_metrics/research/reconfig_bt
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=mixb4 TEST_TIMEOUT=6000 OUT=$PWD/results/mixed_b4.csv RUNS=anticipatory:6,reactive:6,fixed_home:6,fixed_narrow_high:6 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages odom_tf:=false drop_sensors:=camera_rear,lidar,imu_,d435i_color" ./harness2.sh $PWD/worlds/reconfig_mixed.sdf reconfig_mixed 0 0 0.37 0 $PWD/eval_mixed.py > results/mixb4.txt 2>&1
rc=$?; echo "$(date +%T) mixb4 rc $rc"
