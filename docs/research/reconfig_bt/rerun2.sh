#!/bin/bash
# 11 Dec re-runs after: BT progress-window fix, detector width-rate fix, side-slope placement + traces (probe2)
cd ~/swerve_metrics/research/reconfig_bt
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=probe2 OUT=$PWD/results/probe2.csv LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages drop_sensors:=camera_rear,lidar,d435i,tof,imu_" ./harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.12 0 $PWD/probe.py > results/probe2.txt 2>&1; rc=$?; echo "$(date +%T) probe2 rc $rc"
TAG=mix2 TEST_TIMEOUT=6000 OUT=$PWD/results/mixed2.csv RUNS=anticipatory:2,reactive:2,fixed_home:2,fixed_narrow_high:2 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages odom_tf:=false drop_sensors:=camera_rear,lidar,imu_,d435i_color" ./harness2.sh $PWD/worlds/reconfig_mixed.sdf reconfig_mixed 0 0 0.37 0 $PWD/eval_mixed.py > results/mix2.txt 2>&1; rc=$?; echo "$(date +%T) mix2 rc $rc"
echo RECONFIG_RERUN2_DONE
