#!/bin/bash
# probe2 (10:35) was invalid: motor_model.py had lost its exec bit (atomic edit at 10:31, restored 10:42).
while kill -0 468040 2>/dev/null; do sleep 30; done
cd ~/swerve_metrics/research/reconfig_bt
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=probe3 OUT=$PWD/results/probe3.csv LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages drop_sensors:=camera_rear,lidar,d435i,tof,imu_" ./harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.12 0 $PWD/probe.py > results/probe3.txt 2>&1; rc=$?; echo "$(date +%T) probe3 rc $rc"
echo RECONFIG_RERUN3_DONE
