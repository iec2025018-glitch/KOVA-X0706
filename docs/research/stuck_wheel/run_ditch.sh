#!/bin/bash
# ditch-crossing test with the yaml DEFAULT motor (555-class), after run_555.sh finished.
D=$HOME/swerve_metrics/research/stuck_wheel; cd $D
until grep -q "=== m107_rigid_v3 exit" $D/logs/m555.txt 2>/dev/null; do sleep 30; done
echo "=== ditch $(date +%T)"
SW_WORLD=ditch_cross TAG=ditch_m555 MOTOR=m555 LAUNCH_EXTRA="motor_model:=true" OUT=$D/results/ditch.csv \
  TRIALS="D80:straight,D80:walk,D150:straight,D150:walk,D200:straight,D200:walk,D250:straight,D250:walk" \
  ./sw_harness.sh $D/dc_trials.py > $D/logs/ditch_m555.txt 2>&1
echo "=== ditch exit $? $(date +%T)"
