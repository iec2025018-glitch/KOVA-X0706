#!/bin/bash
# run_matrix.sh: the stuck-wheel success table, one sim at a time (same domain 43 / partition stuckwheel).
D=$HOME/swerve_metrics/research/stuck_wheel; cd $D
RIG="P30:base,P30:escape,P45:base,P45:escape,P60:base,P60:escape"
SOFT="SOFT:base,SOFT:escape"
ZONES=$D/worlds/stuck_wheel_soil.yaml
run() {  # tag motor_label trials launch_extra
  echo "=== $1 $(date +%T)"
  TAG=$1 MOTOR=$2 TRIALS=$3 LAUNCH_EXTRA="$4" OUT=$D/results/results.csv TRACE=$D/traces ./sw_harness.sh $D/sw_trials.py > $D/logs/$1.txt 2>&1
  echo "=== $1 exit $? $(date +%T)"; grep ROW $D/logs/$1.txt | cut -c1-260
}
run m330_rigid  m330      "$RIG"  "motor_model:=true"
run m107_rigid  m107enc   "$RIG"  "motor_model:=true motor_variant:=jgb37_520_12v_107rpm_enc"
run m330_soft   m330      "$SOFT" "motor_model:=true soil_model:=true soil_zones:=$ZONES"
run m107_soft   m107enc   "$SOFT" "motor_model:=true motor_variant:=jgb37_520_12v_107rpm_enc soil_model:=true soil_zones:=$ZONES"
