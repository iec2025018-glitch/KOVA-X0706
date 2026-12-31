#!/bin/bash
# run.sh <name> <world.sdf> <suite> <x> <z> "<launch extra>" [graph]
cd "$(dirname "$0")"; H=$HOME/swerve_metrics/masqiller_tests
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DOM=${DOM:-77} PART=cmdtrack TAG=ct_$1
for d in /proc/[0-9]*; do grep -qz "^ROS_DOMAIN_ID=$DOM\$" $d/environ 2>/dev/null && { echo "domain $DOM in use (${d#/proc/})"; exit 4; }; done
echo 700 > /proc/self/oom_score_adj
SIM_GATE_LIGHT_MB=3000 $H/sim_gate.sh 3000 2 || exit 1
LAUNCH_EXTRA="$6" $H/harness_yos.sh $PWD/$2 cmdtrack $4 0 $5 0 $PWD/track.py $PWD/results/$1 $3 $7
