#!/bin/bash
# A/B: slope ladder with the fixed /cmd_vel keepalive (11 Dec). Same world/profile as slope_vnh.sh, user's fixed motor
# (jgb37_520_12v_330rpm + vnh5019), vendor torque and eta 0.6. Compare to results/slope_vnh_330rpm*.txt (pre-fix).
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
export DOM=91 PART=slopeka SENSORS=false
for v in 330rpm 330rpm_eta06; do
  $P/sim_gate.sh 7500 || exit 1
  CASE=ka_vnh_$v TAG=slope_ka_vnh_$v LAUNCH_EXTRA="motor_model:=true motor_variant:=jgb37_520_12v_$v" timeout 1800 ./harness_w.sh $VC slope_test.py > results/slope_ka_vnh_$v.txt 2>&1
  echo "slope_ka_vnh_$v: $(grep -o 'REPORT.*' results/slope_ka_vnh_$v.txt || tail -2 results/slope_ka_vnh_$v.txt)"
done
echo SLOPEKA_DONE
