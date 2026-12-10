#!/bin/bash
# all my domain-101 sims, strictly one at a time (each goes through sim_gate inside harness.sh):
# D1 replay -> tilt check -> 3-wheel fault study -> default slope check -> guard dynamic-limits check
S=$HOME/swerve_metrics/masqiller_tests/stab101; F=$HOME/swerve_metrics/research/fault_tolerant_3wheel/sim; cd $S
echo "$(date +%T) d1";    ONLY=d1 ./run_task1.sh > run_d1.log 2>&1
echo "$(date +%T) tilt";  ./run_tilt.sh > tilt.txt 2>&1; echo "tilt rc $?"
echo "$(date +%T) fault"; (cd $F && ./run_fault.sh)
echo "$(date +%T) dslope"; $F/run_default_slope.sh
echo "$(date +%T) dyn";   ./run_dyn.sh
echo "$(date +%T) QUEUE_ALL_DONE"
