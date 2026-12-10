#!/bin/bash
# proof of no change: default launch (no fault args) slope check 5 / 10 deg, motor model on (as slope_vnh_330rpm)
S=$HOME/swerve_metrics/masqiller_tests/stab101; cd $HOME/swerve_metrics/masqiller_tests
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
SLOPES=5,10 CASE=default_after_fault_edits TAG=dslope SENSORS=false LAUNCH_EXTRA="motor_model:=true" \
  HARNESS_TIMEOUT=1800 $S/harness.sh $SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0 slope_test.py \
  > $S/default_slope.txt 2>&1
echo "dslope: $(grep REPORT $S/default_slope.txt)"
