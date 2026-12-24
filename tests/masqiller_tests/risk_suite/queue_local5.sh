#!/bin/bash
# queue_local5.sh <queue_local4 pid>: clean RTF-invariance (R3 lean vs R4 base) and repeatability (R3 vs R5 lean) pairs on ONE
# src_sha (R1/R2 ran on older code). Each run is skipped... no: if the src_sha changed since R3 the pair is flagged in the compare file.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 rs_analyze.py runs/R3_live_lean_rep > runs/R3_live_lean_rep.analyze.txt 2>&1
env DOM=52 MEM_MIN=3000 T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R4_live_base reconf > runs/R4_live_base.out 2>&1
python3 rs_compare.py runs/R3_live_lean_rep runs/R4_live_base rtf34 > runs/compare_rtf34.txt 2>&1
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R5_live_lean_rep2 reconf > runs/R5_live_lean_rep2.out 2>&1
python3 rs_compare.py runs/R3_live_lean_rep runs/R5_live_lean_rep2 rep35 > runs/compare_rep35.txt 2>&1
for r in R3_live_lean_rep R4_live_base R5_live_lean_rep2; do python3 -c "import json;print('$r',json.load(open('runs/$r/version.json'))['src_sha'])"; done > runs/src_sha_R345.txt 2>&1
