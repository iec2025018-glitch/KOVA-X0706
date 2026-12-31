#!/bin/bash
# course.sh <tag> <limit_N | default> : reconf course with the width log
cd $(dirname $(realpath $0))
T=$1; L=$2; W=$PWD; RS=$HOME/swerve_metrics/masqiller_tests/risk_suite
export DOM=81 MEM_MIN=3500 MAXSIMS=2 LEGS=0 T_SIM=220 T_WALL=2400 WINDOWS=0
if [ $L != default ]; then export SPAWN_EXTRA="width_effort:=$L" NC_EXPECT=5; else unset SPAWN_EXTRA; export NC_EXPECT=6; fi
./rs_run_w.sh $T reconf > $T.out 2>&1
