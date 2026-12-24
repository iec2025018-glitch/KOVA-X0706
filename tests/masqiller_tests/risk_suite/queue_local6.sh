#!/bin/bash
# queue_local6.sh <queue_local4 pid>: after R3 -> install grass v4 (main's order) -> Y2b_meadow_lean_v4 -> R4 base, R5 lean, R6 lean
# on the new src_sha (R4 vs R5 = RTF pair, R5 vs R6 = repeatability pair). Shutdown fix comes after, by hand.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 rs_analyze.py runs/R3_live_lean_rep > runs/R3_live_lean_rep.analyze.txt 2>&1
if FORCE=1 $HOME/swerve_metrics/masqiller_tests/grassfix/staged_v4/install.sh > runs/install_v4.txt 2>&1; then
  DOM=52 nohup setsid ./live_info.sh Y2b_meadow_lean_v4 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
  env DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=200 LEGS=2 T_WALL=2400 ./rs_run.sh Y2b_meadow_lean_v4 yosemite_meadow > runs/Y2b_meadow_lean_v4.out 2>&1
  f=~/swerve_metrics/.yosemite_live; sed 's/^STATUS=.*//' $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date '+%F %T')"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
  python3 rs_analyze.py runs/Y2b_meadow_lean_v4 > runs/Y2b_meadow_lean_v4.analyze.txt 2>&1
else echo "$(date +%T) install_v4 failed: Y2b v4 skipped" >> runs/install_v4.txt; fi
env DOM=52 MEM_MIN=3000 T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R4_live_base reconf > runs/R4_live_base.out 2>&1
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R5_live_lean_rep2 reconf > runs/R5_live_lean_rep2.out 2>&1
python3 rs_compare.py runs/R4_live_base runs/R5_live_lean_rep2 rtf45 > runs/compare_rtf45.txt 2>&1
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R6_live_lean_rep3 reconf > runs/R6_live_lean_rep3.out 2>&1
python3 rs_compare.py runs/R5_live_lean_rep2 runs/R6_live_lean_rep3 rep56 > runs/compare_rep56.txt 2>&1
for r in R4_live_base R5_live_lean_rep2 R6_live_lean_rep3; do python3 rs_analyze.py runs/$r > runs/$r.analyze.txt 2>&1
  python3 -c "import json;print('$r',json.load(open('runs/$r/version.json'))['src_sha'])"; done > runs/src_sha_R456.txt 2>&1
