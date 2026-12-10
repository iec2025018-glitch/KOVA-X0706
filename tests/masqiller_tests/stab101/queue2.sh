#!/bin/bash
# after queue.sh: a short fault smoke test, then the default slope check, then the full fault study
S=$HOME/swerve_metrics/masqiller_tests/stab101; F=$HOME/swerve_metrics/research/fault_tolerant_3wheel/sim
while kill -0 452526 2>/dev/null; do sleep 20; done
cd $F
./run_fault.sh
$F/run_default_slope.sh
echo QUEUE2_DONE
