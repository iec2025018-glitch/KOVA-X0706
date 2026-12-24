#!/bin/bash
# phys_check.sh <tag> <world.sdf> : demo robot (same spawn flags as the demo), no stack; then lift_test, step_test
# (flat, step_60, step_75, low_mu), slope_test (5, 10 deg) in the same sim. Results in results/<tag>.txt
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; T=$HOME/swerve_metrics/masqiller_tests; cd $W; TAG=$1; SDF=$2
SDF=$SDF POSE="x:=0.0 y:=0.0 z:=0.12 yaw:=0.0" STACK=none WINDOWS=0 \
RUN_AFTER="cd $T; export WORLD=validation_courses CASE=$TAG; timeout 300 python3 lift_test.py; SCEN=flat,step_60,step_75,low_mu timeout 900 python3 rtf_opt/step_test.py; SLOPES=5,10 timeout 900 python3 slope_test.py" \
  ./demo_bench.sh $TAG custom > $W/results/$TAG.txt 2>&1
