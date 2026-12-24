#!/bin/bash
# run_remote_matrix.sh A|B : the R2 paper matrix on laptop 2 (WSL, via ~/remote_sim/run_remote.sh), one lane per slot.
#   lane A: gm37_main (P30/45/60/80 x base/escape/select x 5), gm37_abl (P60 x noorient/nogate/reverse/narrow x 5), m107_p45 (P45 x 3 x 5)
#   lane B: gm37_ditch (D80/150/200/250 x straight/walk x 3), m330_main (P30/45/60 x base/escape/select x 5), m330_narrow (P45/60 x 5)
# stuck_escape v3.1 (heading guard, 24 Dec Y3 fix): escape/select = known open lane (side exits), *_narrow = lane unknown
# Waits for ~/remote_sim/READY. Results come back in place: results/paper_<tag>.csv, logs/, traces/paper/.
N=$HOME/swerve_metrics/masqiller_tests/stuck_wheel; RR=$HOME/remote_sim/run_remote.sh; L=$1
until [ -e $HOME/remote_sim/READY ]; do sleep 60; done
HEAD=$(git -C $HOME/KOVA-X0706 rev-parse --short HEAD 2>/dev/null); DIRTY=$([ -n "$(git -C $HOME/KOVA-X0706 status --porcelain 2>/dev/null)" ] && echo 1 || echo 0)
gen() { python3 -c "import sys; c,s,n=sys.argv[1].split(','),sys.argv[2].split(','),int(sys.argv[3]); print(','.join(f'{a}:{b}:{r}' for r in range(1,n+1) for a in c for b in s))" "$1" "$2" "$3"; }
run() {  # tag motor world test trials
  echo "=== $1 $(date +%T) lane $L"
  $RR --id sw_$1_$(date +%H%M) --timeout 15000 --inplace --fetch ~/swerve_metrics/masqiller_tests/stuck_wheel/results \
      --fetch ~/swerve_metrics/masqiller_tests/stuck_wheel/logs --fetch ~/swerve_metrics/masqiller_tests/stuck_wheel/traces -- \
      "cd ~/swerve_metrics/masqiller_tests/stuck_wheel && mkdir -p logs results traces/paper && SW_DOM=\$ROS_DOMAIN_ID SW_PART=\$GZ_PARTITION SW_GIT_HEAD=$HEAD SW_GIT_DIRTY=$DIRTY SW_WORLD=$3 TAG=$1 MOTOR=$2 TRIALS=$5 LAUNCH_EXTRA='motor_model:=true' OUT=\$PWD/results/paper_$1.csv TRACE=\$PWD/traces/paper TEST_TIMEOUT=14000 ./sw_harness.sh \$PWD/$4 > logs/paper_$1.txt 2>&1"
  echo "=== $1 exit $? $(date +%T)"
}
if [ "$L" = A ]; then
  run gm37_main gm37   stuck_wheel sw_trials.py "$(gen P30,P45,P60,P80 base,escape,select 5)"
  run gm37_abl  gm37   stuck_wheel sw_trials.py "$(gen P60 escape_noorient,escape_nogate,reverse,escape_narrow 5)"
  run m107_p45  m107enc stuck_wheel sw_trials.py "$(gen P45 base,escape,select 5)"
else
  run gm37_ditch gm37  ditch_cross dc_trials.py "$(gen D80,D150,D200,D250 straight,walk 3)"
  run m330_main  m330  stuck_wheel sw_trials.py "$(gen P30,P45,P60 base,escape,select 5)"
  run m330_narrow m330 stuck_wheel sw_trials.py "$(gen P45,P60 escape_narrow 5)"
fi
echo "=== lane $L done $(date +%T)"
