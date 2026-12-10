#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
run() { local tag=$1; shift; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-150 || true) [$(grep -m1 -E 'controllers active|WORLD DIED' results/$tag.txt)]"; }
lev() { export DOM=75 PART=lev SETTLE=25
  LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=false" run rub_lev_twist ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 physics_check.py; }
lev2() { export DOM=76 PART=lev2 SETTLE=25
  LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=true" run rub_lev_full ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 physics_check.py; }
lev & sleep 20; lev2 & wait; echo FIXES_DONE
