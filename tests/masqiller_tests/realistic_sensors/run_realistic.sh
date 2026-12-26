#!/bin/bash
# run_realistic.sh <run_name> <reconf|yosemite_meadow|yosemite_reconf> [T_SIM]
# Drive one course with datasheet sensor noise and estimated attitude. Defaults elsewhere are not changed.
H=$(cd "$(dirname "$0")" && pwd); RS=$HOME/swerve_metrics/masqiller_tests/risk_suite
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd $RS
env MASQ_SENSOR_NOISE=datasheet SPAWN_EXTRA="imu_filter:=false attitude_source:=filtered" STACK_LAUNCH=$H/realistic_stack.launch.py \
  RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' PROFILE=lean LEGS=2 T_SIM=${3:-200} T_WALL=2400 ROS_DOMAIN_ID=54 GZ_PARTITION=rs_real DOM=54 ./rs_run.sh $1 $2 > runs/$1.out 2>&1
python3 rs_analyze.py runs/$1 > runs/$1.analyze.txt 2>&1; tail -n 1 runs/$1.analyze.txt
