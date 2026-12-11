#!/bin/bash
# 11 Dec re-run: VO frame pairing fixed (loc_run.py + visual_odometry.py), rosbag --topics fixed, D435i at 10 Hz
# (ROS side could not sustain 30 Hz: noisy depth 5 Hz); ramp at 4 deg (10 deg is beyond the motor at eta 0.297 and 0.6).
cd ~/swerve_metrics/masqiller_tests/loc
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
B="cascade:=stages odom_tf:=false sensor_noise:=datasheet sensor_delay:=false motor_model:=true drop_sensors:=tof,camera_rear sensor_rates:=d435i:10"
LAUNCH_EXTRA="$B surface:=asphalt" SCEN="square:1,fig8:1" FRAMES=1 BAG=1 TEST_TIMEOUT=1500 ./harness.sh dev2 $PWD/worlds/loc_arena_asphalt.sdf loc_arena -1.0 0.5 0.12 0.0 loc_run.py > results/dev2.txt 2>&1; rc=$?; echo "$(date +%T) dev2 rc $rc"
LAUNCH_EXTRA="$B surface:=sand" SCEN="ramp:2" SPEED=0.3 FRAMES=1 BAG=1 TEST_TIMEOUT=1800 ./harness.sh ramp2 $PWD/worlds/loc_arena_asphalt_ramp4.sdf loc_arena -10.5 -6.0 0.12 0.0 loc_run.py > results/ramp2.txt 2>&1; rc=$?; echo "$(date +%T) ramp2 rc $rc"
echo LOC_RERUN2_DONE
