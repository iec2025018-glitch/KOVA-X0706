#!/bin/bash
# Rubicon tip-over reproduction (dof_demo steps 27-28), after the penetration runs, one sim at a time
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
until grep -q PEN_DONE results_pen.log 2>/dev/null; do sleep 30; done
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=87 PART=tip LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2"
for c in isolated separate nowidth full; do CASE=$c run tip_$c ./harness_w.sh $RUB tip_repro.py; done
echo TIP_DONE
