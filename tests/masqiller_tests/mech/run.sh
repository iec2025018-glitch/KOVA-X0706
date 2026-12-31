#!/bin/bash
# kerb drive-over (scripted 0.25 m/s, lift 0) for the three fork collision variants. Domain 77, waits for a free sim slot.
T=$HOME/swerve_metrics/masqiller_tests; cd $T/mech; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for h in 20 25; do for v in plate full trim; do
  tag=kerb${h}_$v
  $T/sim_gate.sh 3500 2 >>gate.log 2>&1 || { echo "$tag GATE_REFUSED"; continue; }
  env MASQILLER_FORK_COLLISION=true MASQILLER_FORK_SHAPE=$v DOM=77 PART=mech TAG=mech_$tag SENSORS=false LAUNCH_EXTRA="sensors:=false motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc" timeout 900 $T/harness_yos.sh $T/mech/kerb$h.sdf masqiller_test 0 0 0.12 0 $T/mech/kerb.py > $tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^REPORT' $tag.log || echo NO_REPORT)"
done; done; echo DONE
