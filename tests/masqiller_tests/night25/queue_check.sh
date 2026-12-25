#!/bin/bash
# after the regression suite: checklist runs, one sim at a time
N=$HOME/swerve_metrics/masqiller_tests/night25; T=$HOME/swerve_metrics/masqiller_tests; cd $N
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
while [ -d /proc/$1 ]; do sleep 20; done
r() { local tag=$1 sdf=$2 py=$3; shift 3; $T/sim_gate.sh 4000 2>>gate.log || return; env DOM=96 PART=n25_$tag TAG=n25_$tag SENSORS=false "$@" timeout 900 $T/harness_yos.sh $N/$sdf masqiller_test 0 0 0.12 0 $py > $tag.log 2>&1; echo "$(date +%T) $tag rc $?"; grep -h '^REPORT' $tag.log; }
r flat flat_side0.sdf $N/check_list.py LAUNCH_EXTRA=sensors:=false
r side25 flat_side25.sdf $N/check_list.py MODE=side LAUNCH_EXTRA=sensors:=false
r moves flat_side0.sdf $T/physics_check.py LAUNCH_EXTRA=sensors:=false
echo QUEUE_DONE
