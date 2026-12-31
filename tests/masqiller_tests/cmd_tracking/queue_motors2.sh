#!/bin/bash
# change 62: does the 555 stuck-detector parameter set cause the false STUCKs? same course with the 520 set (MASQ_PROPRIO=520)
R=$HOME/swerve_metrics/masqiller_tests/risk_suite; Q=$(dirname "$(realpath "$0")")/results/queue_motors.log
until grep -q 'QUEUE DONE' $Q; do sleep 15; done
course() { n=$1; lm=$2; pp=$3; echo "== $(date +%T) $n"
  (cd $R; env MASQ_PROPRIO=$pp MASQ_LIFT_MOTOR=$lm MASQ_SENSOR_NOISE=off STACK_LAUNCH=$R/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' \
    PROFILE=lean LEGS=2 T_SIM=300 T_WALL=2400 MEM_MIN=4000 MAXSIMS=2 REMOTE_SLOT=1 ROS_DOMAIN_ID=79 GZ_PARTITION=m62 \
    ./rs_run.sh $n reconf > runs/$n.out 2>&1); tail -n 1 $R/runs/$n/analysis.txt; echo "stuck=$(grep -c 'stuck: {' $R/runs/$n/stack.log)"; }
course M62_old_p520 stepper 520
course M62_new_p520 dc 520
course M62_new_p520b dc 520
echo QUEUE2 DONE
