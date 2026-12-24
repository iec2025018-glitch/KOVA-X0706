#!/bin/bash
# yjob.sh: laptop-2 job (one slot): Yosemite A/B list yb1.txt, then the 2 ms physics check on the validation courses
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W; mkdir -p logs results
./batch.sh yb1.txt
export MOTOR=gm37_555pm_12v_250rpm_enc CLOCK=200 FAST=1
./phys_check.sh p_1ms $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf; echo "$(date +%T) p_1ms done"
./phys_check.sh p_2ms $W/worlds/validation_courses_2ms.sdf; echo "$(date +%T) p_2ms done; YJOB_DONE"
