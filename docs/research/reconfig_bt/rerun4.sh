#!/bin/bash
# 11 Dec 13:15 combined re-run after the mix2 / probe3 review fixes:
#  - motor_model.py: current bounded by the supply (phantom wheel load had latched the battery BMS cut -> dead drive)
#  - eval_mixed.py: fresh motor model (battery) per run, battery + BMS in traces, bms_cut outcome, os._exit (rc 134)
#  - probe.py: BMS-cut restart / invalid rows, side placement accepts the static spring lean (guard_stop outcome),
#    tip / fall / off-course never ok, slope rows stop before the free top edge
# probe4 = only the rows that changed (the m330 rows after the probe3 BMS cut + side20_narrow + slope5), then mix3.
cd ~/swerve_metrics/research/reconfig_bt
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=probe4 OUT=$PWD/results/probe4.csv TRIALS=side20_narrow_h80,side20_home_h0,side15_narrow_h80,gap560_w-090,slope5_h0 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages drop_sensors:=camera_rear,lidar,d435i,tof,imu_" ./harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.12 0 $PWD/probe.py > results/probe4.txt 2>&1
rc=$?; echo "$(date +%T) probe4 rc $rc"
TAG=mix3 TEST_TIMEOUT=6000 OUT=$PWD/results/mixed3.csv RUNS=anticipatory:3,reactive:3,fixed_home:3,fixed_narrow_high:3 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages odom_tf:=false drop_sensors:=camera_rear,lidar,imu_,d435i_color" ./harness2.sh $PWD/worlds/reconfig_mixed.sdf reconfig_mixed 0 0 0.37 0 $PWD/eval_mixed.py > results/mix3.txt 2>&1
rc=$?; echo "$(date +%T) mix3 rc $rc"
echo RECONFIG_RERUN4_DONE
