#!/bin/bash
# val_run.sh <tag> [VAR=value ...]: full out-and-back demo drive on the frozen stack, bench.py over the whole drive
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W; TAG=$1; shift
U=$W/logs/$TAG.until; rm -f $U
env FROZEN=$W/frozen_pre "$@" STACK=$W/stack.launch.py UNTIL_FILE=$U WARM=5 WIN=3000 \
  RUN_AFTER="WORLD_NAME=\$WN WARM=5 WIN=3000 TAG=$TAG UNTIL_FILE=$U python3 $W/bench.py > $W/results/$TAG.txt 2>&1 & B=\$!; $W/val_wait.sh; touch $U; wait \$B" \
  ./demo_bench.sh $TAG ${WORLD:-reconf}
