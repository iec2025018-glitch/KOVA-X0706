#!/bin/bash
# change 62 (1 Jan 2027): new default motors (555 model, DC lifts, 5:1) vs the old sim defaults; ROS domain 79, one sim at a time
cd "$(dirname "$0")"
OLD="motor_model:=false lift_motor:=stepper"
r() { n=$1; echo "== $(date +%T) $n"; DOM=79 timeout 2400 ./run.sh "$@" > results/run_$n.log 2>&1; echo "rc=$? $(date +%T)"; python3 analyze.py results/$n > results/analyze_$n.log 2>&1; }
r m62_flat_new flat.sdf full 0 0.15 ""
r m62_flat_old flat.sdf full 0 0.15 "$OLD"
r m62_lift_new flat.sdf lift 0 0.15 ""
r m62_lift_old flat.sdf lift 0 0.15 "$OLD"
r m62_slope10_new slope10.sdf slope 0 0.18 ""
r m62_slope10_old slope10.sdf slope 0 0.18 "$OLD"
# regression: reconf course out and back (same set-up as noise job's clean regression C1)
R=$HOME/swerve_metrics/masqiller_tests/risk_suite
course() { n=$1; lm=$2; echo "== $(date +%T) $n"
  (cd $R; env MASQ_LIFT_MOTOR=$lm MASQ_SENSOR_NOISE=off STACK_LAUNCH=$R/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' \
    PROFILE=lean LEGS=2 T_SIM=300 T_WALL=2400 MEM_MIN=4000 MAXSIMS=2 REMOTE_SLOT=1 ROS_DOMAIN_ID=79 GZ_PARTITION=m62 \
    ./rs_run.sh $n reconf > runs/$n.out 2>&1); tail -n 1 $R/runs/$n/analysis.txt; }
course M62_new dc
course M62_old stepper
course M62_new2 dc
echo QUEUE DONE
