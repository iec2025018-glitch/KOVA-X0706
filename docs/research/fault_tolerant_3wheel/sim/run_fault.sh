#!/bin/bash
# 3-wheel fault study session (domain 101, via sim_gate in harness.sh). Resumable: fault_eval.json keeps done tests.
S=$HOME/swerve_metrics/masqiller_tests/stab101; F=$HOME/swerve_metrics/research/fault_tolerant_3wheel/sim
cd $F
OUT=$F/fault_eval.json ROBOT_ENV="MASQILLER_ELECTRONICS=true" TAG=${TAG:-fault3w} SENSORS=false \
  LAUNCH_EXTRA="motor_model:=true fault_injection:=true fault_mode:=aware fault_detector:=true" \
  HARNESS_TIMEOUT=${TMO:-5400} $S/harness.sh $F/fault3w.sdf fault3w 0 0 0.03 0 $F/fault_eval.py > $F/run_${TAG:-fault3w}.txt 2>&1
echo "fault rc $?"
