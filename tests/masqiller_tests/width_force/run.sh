#!/bin/bash
# run.sh <limit_N | default> <assist true|false> [feedback] : static width test on the flat start of reconf_demo
cd $(dirname $(realpath $0))
L=$1; A=${2:-true}; X="motor_model:=true width_assist:=$A"; [ $L != default ] && X="$X width_effort:=$L"
N=$L; [ $A = false ] && N=${L}_noassist; [ "${3:-}" = feedback ] && { X="$X chassis_feedback:=true"; N=${N}_feedback; }
export NC_EXPECT=$([ $L = default ] && echo 6 || echo 5) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 DOM=81 PART=wf81 TAG=wf_$N LAUNCH_EXTRA="$X"
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 2500 2 || exit 1
D=$HOME/swerve_metrics/masqiller_tests/planning/demo; WN=$(grep -o '<world name="[^"]*' $D/reconf_demo.sdf | head -1 | cut -d'"' -f2)
$PWD/harness.sh $D/reconf_demo.sdf $WN 0 0 0.37 0 $PWD/wtest.py $PWD/res_$N.json
