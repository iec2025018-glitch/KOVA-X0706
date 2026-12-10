#!/bin/bash
# serialize all my domain-101 runs: wait for run_task1 (phys) to end, then d1 relaunch, then tilt.
S=$HOME/swerve_metrics/masqiller_tests/stab101; cd $S
while kill -0 415503 2>/dev/null; do sleep 20; done
ONLY=d1 ./run_task1.sh > run_d1.log 2>&1
./run_tilt.sh > tilt.txt 2>&1
echo "tilt rc $?"
for f in ${EXTRA_QUEUE:-}; do bash $f; done
echo QUEUE_DONE
