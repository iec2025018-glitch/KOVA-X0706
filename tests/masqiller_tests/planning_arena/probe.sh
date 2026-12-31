#!/bin/bash
T=$HOME/swerve_metrics/masqiller_tests/planning_arena; cd $T
export PART=plan9 PLAN_DOMAIN=63 TAG=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 MEM_MIN=4500 SIM_GATE_RESERVE_MB=1500
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true"
$HOME/swerve_metrics/masqiller_tests/planning/harness.sh $T/plan_arena.sdf plan_arena ${SX:-13} 0 0.25 0 $T/probe_gap.py > results/$1.txt 2>&1
