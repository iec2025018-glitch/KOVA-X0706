#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; R=$P/rtf_opt; cd $R
$P/sim_gate.sh 7500 || exit 1
TAG=dbg CASE=dbg SENSORS=true RTF_CAP=0 STEP=0.002 PHASES="settle:4,rest:10,straight:8,arc:8,slalom:8" timeout 600 ./harness_rtf.sh $R/worlds/flat_s2.sdf masqiller_test -8 -6 0.12 0 rtf_prof.py > results/dbg.txt 2>&1
echo done
