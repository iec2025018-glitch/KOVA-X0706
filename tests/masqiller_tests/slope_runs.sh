#!/bin/bash
# C1 slope ladder: ideal servos vs the A5 motor model (datasheet 200 rpm; eta 0.6 what-if). One sim at a time.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
until grep -q GUARD_DONE results_guard.log 2>/dev/null; do sleep 30; done
export DOM=91 PART=slope SENSORS=false
CASE=ideal run slope_ideal ./harness_w.sh $VC slope_test.py
CASE=m200 LAUNCH_EXTRA="motor_model:=true" run slope_m200 ./harness_w.sh $VC slope_test.py
CASE=m200_eta06 LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_200rpm_eta06" run slope_m200e ./harness_w.sh $VC slope_test.py
CASE=m107 LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_107rpm_enc" run slope_m107 ./harness_w.sh $VC slope_test.py
echo SLOPE_DONE
