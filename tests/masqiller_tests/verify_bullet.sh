#!/bin/bash
# After the Bullet switch + IMU filter: re-check driving on Rubicon and the leveller on a noisy IMU. One sim at a time.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
until grep -q TIPB_DONE results_tipb.log 2>/dev/null; do sleep 30; done
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-900 || tail -2 results/$tag.txt)"; }
export DOM=89 PART=vb
run vb_phys_rubicon ./harness_w.sh $RUB physics_check.py
LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true sensor_noise:=datasheet" run vb_lev_noise ./harness_w.sh $RUB lev_rest.py
echo VB_DONE
