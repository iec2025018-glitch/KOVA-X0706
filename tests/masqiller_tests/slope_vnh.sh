#!/bin/bash
# After the L298N ladder: switch the default driver to the VNH5019 and run the same four motors.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
Y=$HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml
until grep -q SLOPEL298_DONE results_slope_l298.log 2>/dev/null; do sleep 30; done
sed -i 's/^  driver: l298n /  driver: vnh5019 /' $Y; grep -n "^  driver:" $Y
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1800 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=91 PART=slopevnh SENSORS=false
for v in 330rpm 330rpm_eta06 107rpm 107rpm_enc; do
  CASE=vnh_$v LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_$v" run slope_vnh_$v ./harness_w.sh $VC slope_test.py
done
echo SLOPEVNH_DONE
