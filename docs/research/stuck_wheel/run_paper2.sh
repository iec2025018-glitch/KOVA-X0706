#!/bin/bash
# Paper matrix R2 (reordered copy of run_paper.sh: ditch first; tags *_b) (24 Dec, coordinator): seeded repeats, rep-major order (partial results stay balanced).
# One sim at a time (domain 43 / partition stuckwheel); the harness honours .not_before and .skip_tags.
# Results: results/paper_<tag>.csv ; table: python3 wilson_table.py
D=$HOME/swerve_metrics/research/stuck_wheel; cd $D
until grep -q "=== paper matrix done" $D/logs/paper.txt 2>/dev/null; do sleep 30; done   # after the superseded run_paper.sh (all its tags skipped)
gen() {  # gen "cells" "strategies" n  -> rep-major TRIALS list
  python3 -c "import sys; c,s,n=sys.argv[1].split(','),sys.argv[2].split(','),int(sys.argv[3]); print(','.join(f'{a}:{b}:{r}' for r in range(1,n+1) for a in c for b in s))" "$1" "$2" "$3"; }
run() {  # tag motor world test trials extra
  echo "=== $1 $(date +%T) yaml default $(grep -m1 -E '^  variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}')"
  SW_WORLD=$3 TAG=$1 MOTOR=$2 TRIALS=$5 LAUNCH_EXTRA="motor_model:=true $6" OUT=$D/results/paper_$1.csv TRACE=$D/traces/paper \
    TEST_TIMEOUT=14000 ./sw_harness.sh $D/$4 > $D/logs/paper_$1.txt 2>&1
  echo "=== $1 exit $? $(date +%T) rows $(($(wc -l < $D/results/paper_$1.csv 2>/dev/null || echo 1) - 1))"
}
run gm37_ditch_b gm37   ditch_cross dc_trials.py "$(gen D80,D150,D200,D250 straight,walk 3)"
run gm37_main_b gm37    stuck_wheel sw_trials.py "$(gen P30,P45,P60,P80 base,escape,select 5)"
run m330_main_b m330    stuck_wheel sw_trials.py "$(gen P30,P45,P60 base,escape,select 5)"
run gm37_abl_b gm37     stuck_wheel sw_trials.py "$(gen P60 escape_noorient,escape_nogate,reverse 5)"
run m107_p45_b m107enc  stuck_wheel sw_trials.py "$(gen P45 base,escape,select 5)"
echo "=== paper matrix done $(date +%T)"
