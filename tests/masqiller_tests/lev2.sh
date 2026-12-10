#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
run() { local tag=$1; shift; TAG=$tag timeout 1200 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-400 || true)"; }
( export DOM=81 PART=l1; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2" run lev_off ./harness_w.sh $RUB lev_rest.py ) &
sleep 10; ( export DOM=82 PART=l2; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=false" run lev2_twist ./harness_w.sh $RUB lev_rest.py ) &
sleep 10; ( export DOM=83 PART=l3; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=true" run lev2_full ./harness_w.sh $RUB lev_rest.py ) &
wait; echo LEV2_DONE
