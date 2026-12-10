#!/bin/bash
# Stage D1 stability guard: does it prevent the Rubicon flip, and does it leave normal driving alone? Bullet world.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-700 || tail -2 results/$tag.txt)"; }
export DOM=90 PART=guard
LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 stability_guard:=true" CASE=full run guard_full ./harness_w.sh $RUB tip_repro.py; mv -f results/tip_full.csv results/guard_full.csv
LAUNCH_EXTRA="stability_guard:=true" run guard_phys ./harness_w.sh $RUB physics_check.py
echo GUARD_DONE
