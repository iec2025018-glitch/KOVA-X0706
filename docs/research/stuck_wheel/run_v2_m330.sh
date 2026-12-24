#!/bin/bash
# re-run the m330 rigid ESCAPE rows with stuck_escape v2 (ORIENT + diagonal backstop) after run_matrix.sh finished.
D=$HOME/swerve_metrics/research/stuck_wheel; cd $D
until grep -q "=== m107_soft exit" $D/logs/matrix.txt; do sleep 30; done
echo "=== m330_rigid_v2 $(date +%T)"
TAG=m330_rigid_v2 MOTOR=m330 TRIALS="P30:escape,P45:escape,P60:escape" LAUNCH_EXTRA="motor_model:=true" \
  OUT=$D/results/results.csv TRACE=$D/traces ./sw_harness.sh $D/sw_trials.py > $D/logs/m330_rigid_v2.txt 2>&1
echo "=== m330_rigid_v2 exit $? $(date +%T)"
