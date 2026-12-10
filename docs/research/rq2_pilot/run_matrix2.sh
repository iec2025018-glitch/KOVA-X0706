#!/bin/bash
# RQ2 pilot matrix: one sim per motor configuration, every course x strategy as a trial in that sim.
# Usage: run_matrix.sh [ideal|m330|eta06 ...]   (default: all three). Env TRIALS overrides the trial list.
D=$HOME/swerve_metrics/research/rq2_pilot; cd $D
W=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf
T=${TRIALS:-C8:S0r,C8:S0f,C8:S1,C8:S2,C8:S2b,C8:S3,C8:S4,C8:S2u,C8:S3u,C8:S4u,C5:S0r,C5:S0f,C5:S1,C5:S2,C5:S2b,C5:S3r,C5:S4,C5:S2u,C5:S3u}
for M in ${@:-ideal m330 eta06}; do
  case $M in
    ideal) EX="";;
    m330)  EX="motor_model:=true";;
    eta06) EX="motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06";;
  esac
  echo "=== $M $(date +%T)"
  PART=rq2$M TAG=rq2$M LAUNCH_EXTRA="$EX" MOTOR=$M TRIALS=$T OUT=$D/${OUT_NAME:-results}.csv TRACE=$D/traces \
    ./rq2_harness.sh $W validation_courses 0.0 0.0 0.12 0 $D/rq2_escape.py > $D/logs/run_${M}_$(date +%H%M).txt 2>&1
  echo "=== $M exit $? $(date +%T)"; grep ROW $D/logs/run_${M}_*.txt | tail -40
done
