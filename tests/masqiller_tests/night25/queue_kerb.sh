#!/bin/bash
N=$HOME/swerve_metrics/masqiller_tests/night25; T=$HOME/swerve_metrics/masqiller_tests; cd $N
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
while [ -d /proc/$1 ]; do sleep 10; done
for f in false true; do tag=kerb_fork_$f; $T/sim_gate.sh 4000 2>>gate.log || continue
  env MASQILLER_FORK_COLLISION=$f DOM=96 PART=n25_$tag TAG=n25_$tag SENSORS=false LAUNCH_EXTRA="sensors:=false motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc" timeout 900 $T/harness_yos.sh $N/flat_kerb20.sdf masqiller_test 0 0 0.12 0 $N/kerb.py > $tag.log 2>&1; echo "$(date +%T) $tag $(grep -h '^REPORT' $tag.log)"; done
echo QUEUE_DONE
