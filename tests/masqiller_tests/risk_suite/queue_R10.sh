#!/bin/bash
# queue_R10.sh: R10_zbase_rep = R9 repeated ALONE (zbase code), to decide whether R9's 3.6 s passage-1 pause is a zbase regression or load.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=1500 ./rs_run.sh R10_zbase_rep reconf > runs/R10_zbase_rep.out 2>&1
python3 rs_analyze.py runs/R10_zbase_rep > runs/R10_zbase_rep.analyze.txt 2>&1; python3 p_eval.py runs/R10_zbase_rep > runs/R10_zbase_rep.peval.txt 2>&1
