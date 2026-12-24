#!/bin/bash
# queue_local3.sh <R2 rs_run pid>: (main laptop) wait for R2, then Y4 (policy final fixes, yosemite_reconf out-and-back,
# start_demo spawn args incl. lidar_l2, 555, lean), its analyses, then R3 and the R1/R2 and R1/R3 comparisons.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; PF=$HOME/swerve_metrics/masqiller_tests/results/policyfix
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 rs_analyze.py runs/R2_live_base > runs/R2_live_base.analyze.txt 2>&1
DOM=52 nohup setsid ./live_info.sh Y4_live_lean 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
env DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=650 LEGS=2 T_WALL=3300 ./rs_run.sh Y4_live_lean yosemite_reconf > runs/Y4_live_lean.out 2>&1
Y=runs/Y4_live_lean
{ echo "== ana_rev reverse 8.5-10.5"; python3 $PF/ana_rev.py $Y/reconf_trace.csv 8.5 10.5
  echo "== check_width_osc"; python3 $PF/check_width_osc.py $Y/reconf_trace.csv
  echo "== out of limits: $(grep -c 'out of limits' $Y/spawn.log)"
  echo "== lidar_l2 in urdf: $(grep -c '<sensor name="lidar_l2"' $HOME/.ros/masqiller_sim/test52_Y4_live_lean/masqiller_sim.urdf 2>/dev/null)"
} > $Y.policy_ana.txt 2>&1
f=~/swerve_metrics/.yosemite_live; sed 's/^STATUS=.*//' $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date '+%F %T')"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R3_live_lean_rep reconf > runs/R3_live_lean_rep.out 2>&1
python3 rs_compare.py runs/R1_live_lean runs/R2_live_base rtf > runs/compare_rtf.txt 2>&1
python3 rs_compare.py runs/R1_live_lean runs/R3_live_lean_rep rep > runs/compare_rep.txt 2>&1
