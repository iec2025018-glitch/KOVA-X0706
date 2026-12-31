#!/bin/bash
# run.sh <limit_N | default>
cd $(dirname $(realpath $0))
L=$1; X="motor_model:=true"; [ $L != default ] && X="$X width_effort:=$L"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 DOM=58 PART=wforce TAG=wf_$L LAUNCH_EXTRA="$X"
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 4000 2 || exit 1
D=$HOME/swerve_metrics/masqiller_tests/planning/demo; WN=$(grep -o '<world name="[^"]*' $D/reconf_demo.sdf | head -1 | cut -d'"' -f2)
$HOME/swerve_metrics/masqiller_tests/harness_yos.sh $D/reconf_demo.sdf $WN 0 0 0.37 0 $PWD/wtest.py $PWD/res_$L.json
