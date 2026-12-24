#!/bin/bash
# queue_local4.sh <Y4 rs_run pid>: wait for Y4, its analyses, then Y2b_meadow_lean_v3 (grass fix), then R3 + comparisons.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; PF=$HOME/swerve_metrics/masqiller_tests/results/policyfix
while kill -0 $1 2>/dev/null; do sleep 10; done
Y=runs/Y4_live_lean
{ echo "== ana_rev reverse 8.5-10.5"; python3 $PF/ana_rev.py $Y/reconf_trace.csv 8.5 10.5
  echo "== check_width_osc"; python3 $PF/check_width_osc.py $Y/reconf_trace.csv
  echo "== out of limits: $(grep -c 'out of limits' $Y/spawn.log)"
  echo "== lidar_l2 in urdf: $(grep -c '<sensor name="lidar_l2"' $HOME/.ros/masqiller_sim/test52_Y4_live_lean/masqiller_sim.urdf 2>/dev/null)"
} > $Y.policy_ana.txt 2>&1
f=~/swerve_metrics/.yosemite_live; sed 's/^STATUS=.*//' $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date '+%F %T')"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
python3 rs_analyze.py runs/Y4_live_lean > runs/Y4_live_lean.analyze.txt 2>&1
DOM=52 nohup setsid ./live_info.sh Y2b_meadow_lean_v3 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
env DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=200 LEGS=2 T_WALL=2400 ./rs_run.sh Y2b_meadow_lean_v3 yosemite_meadow > runs/Y2b_meadow_lean_v3.out 2>&1
f=~/swerve_metrics/.yosemite_live; sed 's/^STATUS=.*//' $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date '+%F %T')"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
python3 rs_analyze.py runs/Y2b_meadow_lean_v3 > runs/Y2b_meadow_lean_v3.analyze.txt 2>&1
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R3_live_lean_rep reconf > runs/R3_live_lean_rep.out 2>&1
python3 rs_compare.py runs/R1_live_lean runs/R2_live_base rtf > runs/compare_rtf.txt 2>&1
python3 rs_compare.py runs/R1_live_lean runs/R3_live_lean_rep rep > runs/compare_rep.txt 2>&1
