#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
until grep -q WIND2_DONE results_wind2.log 2>/dev/null; do sleep 30; done
until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done
export DOM=91 PART=slope SENSORS=false CASE=ideal TAG=slope_ideal2
timeout 1800 ./harness_w.sh $SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0 slope_test.py > results/slope_ideal2.txt 2>&1
echo "slope_ideal2: $(grep -o 'REPORT.*' results/slope_ideal2.txt)"; echo IDEAL2_DONE
