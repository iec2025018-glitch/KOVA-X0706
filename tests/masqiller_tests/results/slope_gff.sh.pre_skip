#!/bin/bash
# Live check of motor_model gravity_feedforward (11 Dec): the slope ladder of slope_keepalive.sh (same world, profile,
# the user's fixed motor jgb37_520_12v_330rpm + vnh5019, vendor eta and eta 0.6) with the slope load unfiltered.
# Compare to results/slope_ka_vnh_*.txt (filter only) and fastsim lite physical (expected: 9-15 cm less free climb at
# the stall limit; identical where the motor climbs). /motor_model/state carries grav= for the steady-load check.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
VC="$SH/worlds/validation/validation_courses.sdf validation_courses 0.0 2.5 0.15 0"
export DOM=93 PART=slopegff SENSORS=false
for v in 330rpm 330rpm_eta06; do
  $P/sim_gate.sh 5000 || exit 1
  echo "$(date +%T) go $v"
  CASE=gff_vnh_$v TAG=slope_gff_vnh_$v LAUNCH_EXTRA="motor_model:=true motor_config:=$P/results/motor_model_gff.yaml motor_variant:=jgb37_520_12v_$v" timeout 1800 ./harness_w.sh $VC slope_test.py > results/slope_gff_vnh_$v.txt 2>&1
  echo "slope_gff_vnh_$v: $(grep -o 'REPORT.*' results/slope_gff_vnh_$v.txt || tail -2 results/slope_gff_vnh_$v.txt)"
done
echo SLOPEGFF_DONE
