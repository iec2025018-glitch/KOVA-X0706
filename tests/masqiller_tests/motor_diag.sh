#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done
export DOM=91 PART=mdiag SENSORS=false TAG=mdiag LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06"
timeout 900 ./harness_w.sh $SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0 motor_diag.py > results/motor_diag.txt 2>&1
echo MDIAG_DONE
