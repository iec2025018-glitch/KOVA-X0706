#!/bin/bash
# C1 slope ladder with the real drive motor (JGB37-520 12 V 330 rpm): datasheet torque and eta 0.6 what-if.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=91 PART=slope330b SENSORS=false
CASE=m330 LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_330rpm" run slope_m330_v2 ./harness_w.sh $VC slope_test.py
CASE=m330_eta06 LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06" run slope_m330e_v2 ./harness_w.sh $VC slope_test.py
echo SLOPE330B_DONE
