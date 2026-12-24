#!/bin/bash
# main table (24 Dec, user decision): the yaml DEFAULT motor (being switched to the 555-class motor by another agent).
# Runs after run_v2_m330.sh. If the default is not a 555 variant yet, the 555 variant is passed explicitly (recorded).
D=$HOME/swerve_metrics/research/stuck_wheel; cd $D
until grep -q "=== m330_rigid_v2 exit" $D/logs/v2.txt 2>/dev/null; do sleep 30; done
ZONES=$D/worlds/stuck_wheel_soil.yaml
for R in rigid soft; do
  YDEF=$(grep -m1 -E '^  variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}')
  case "$YDEF" in *555*) MX="";; *) MX="motor_variant:=ga37_555_12v_200rpm_enc";; esac
  if [ $R = rigid ]; then TR="P30:base,P30:escape,P45:base,P45:escape,P60:base,P60:escape"; EX="motor_model:=true $MX"
  else TR="SOFT:base,SOFT:escape"; EX="motor_model:=true $MX soil_model:=true soil_zones:=$ZONES"; fi
  echo "=== m555_$R $(date +%T) yaml default $YDEF extra '$MX'"
  TAG=m555_$R MOTOR=m555 TRIALS=$TR LAUNCH_EXTRA="$EX" OUT=$D/results/results.csv TRACE=$D/traces ./sw_harness.sh $D/sw_trials.py > $D/logs/m555_$R.txt 2>&1
  echo "=== m555_$R exit $? $(date +%T)"
done
# comparison: 107 rpm encoder escapes again with v3 (the matrix rows used v2)
echo "=== m107_rigid_v3 $(date +%T)"
TAG=m107_rigid_v3 MOTOR=m107enc TRIALS="P45:escape,P60:escape" LAUNCH_EXTRA="motor_model:=true" OUT=$D/results/results.csv TRACE=$D/traces ./sw_harness.sh $D/sw_trials.py > $D/logs/m107_rigid_v3.txt 2>&1
echo "=== m107_rigid_v3 exit $? $(date +%T)"
