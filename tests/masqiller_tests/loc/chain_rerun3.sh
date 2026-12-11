#!/bin/bash
# 11 Dec: dev3 + ramp3 with the large-buffer Fast DDS profile (dev2 lost 92 % of camera frames in DDS shm/socket
# buffers under load; offline 350/350 frames with the profile). Starts after chain_rerun2 (pid 542321).
while kill -0 542321 2>/dev/null; do sleep 30; done
cd ~/swerve_metrics/masqiller_tests/loc
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_DEFAULT_PROFILES_FILE=$PWD/fastdds_large_data.xml
B="cascade:=stages odom_tf:=false sensor_noise:=datasheet sensor_delay:=false motor_model:=true drop_sensors:=tof,camera_rear sensor_rates:=d435i:10"
LAUNCH_EXTRA="$B surface:=asphalt" SCEN="square:1,fig8:1" FRAMES=1 BAG=1 TEST_TIMEOUT=1500 ./harness.sh dev3 $PWD/worlds/loc_arena_asphalt.sdf loc_arena -1.0 0.5 0.12 0.0 loc_run.py > results/dev3.txt 2>&1; rc=$?; echo "$(date +%T) dev3 rc $rc"
LAUNCH_EXTRA="$B surface:=sand" SCEN="ramp:2" SPEED=0.3 FRAMES=1 BAG=1 TEST_TIMEOUT=1800 ./harness.sh ramp3 $PWD/worlds/loc_arena_asphalt_ramp4.sdf loc_arena -10.5 -6.0 0.12 0.0 loc_run.py > results/ramp3.txt 2>&1; rc=$?; echo "$(date +%T) ramp3 rc $rc"
echo LOC_RERUN3_DONE
