#!/bin/bash
# queue_Y5.sh <queue_R7 pid>: DEMO_TURN=1 exhibition fallback check over a full yosemite_reconf out-and-back (the h start only checks 3 m).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
while kill -0 $1 2>/dev/null; do sleep 10; done
DOM=52 nohup setsid ./live_info.sh Y5_turn_lean 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
env DOM=52 DEMO_TURN=1 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=420 LEGS=2 T_WALL=1500 ./rs_run.sh Y5_turn_lean yosemite_reconf > runs/Y5_turn_lean.out 2>&1
f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
python3 rs_analyze.py runs/Y5_turn_lean > runs/Y5_turn_lean.analyze.txt 2>&1
