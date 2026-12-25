#!/bin/bash
N=$HOME/swerve_metrics/masqiller_tests/night25; T=$HOME/swerve_metrics/masqiller_tests; cd $N
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
M="sensors:=false motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc"
r() { local tag=$1 py=$2 extra=$3; $T/sim_gate.sh 4000 2>>gate.log || return; env DOM=96 PART=n25_$tag TAG=n25_$tag SENSORS=false LAUNCH_EXTRA="$extra" timeout 900 $T/harness_yos.sh $N/flat_side0.sdf masqiller_test 0 0 0.12 0 $py > $tag.log 2>&1; echo "$(date +%T) $tag rc $?"; }
r probe_ideal $N/probe.py "sensors:=false"
r probe_motor $N/probe.py "$M"
r moves_motor $T/physics_check.py "$M"
r flat_motor $N/check_list.py "$M"
echo QUEUE_DONE
