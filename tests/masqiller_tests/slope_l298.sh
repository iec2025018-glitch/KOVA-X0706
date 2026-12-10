#!/bin/bash
# C1 slope ladder with the real power chain: 3S LiPo + L298N (~2.5 V drop). 330 rpm (owned) vs 107 rpm (proposed).
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=91 PART=slopel298 SENSORS=false
for v in 330rpm 330rpm_eta06 107rpm 107rpm_enc; do
  CASE=l298_$v LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_$v" run slope_l298_$v ./harness_w.sh $VC slope_test.py
done
echo SLOPEL298_DONE
