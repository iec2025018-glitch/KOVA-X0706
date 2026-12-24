#!/bin/bash
# queue_local.sh: integration (b), RTF invariance (c), repeatability (d) on the LIVE stack, then the Yosemite meadow lane,
# one sim at a time on the main laptop (cap 2 machine-wide, RL also runs here). ONLY="tag ..." restricts.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
run() { local tag=$1 world=$2; shift 2; [ -n "${ONLY:-}" ] && [[ " $ONLY " != *" $tag "* ]] && return
  env DOM=${DOM:-52} T_WALL=3600 "$@" ./rs_run.sh $tag $world > runs/$tag.out 2>&1; }
[ -z "${ONLY:-}" ] && DOM=52 nohup setsid ./live_info.sh Y2b_meadow_lean 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
run Y2b_meadow_lean yosemite_meadow PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=200 LEGS=2
run R1_live_lean reconf PROFILE=lean T_SIM=360 LEGS=4
run R2_live_base reconf T_SIM=360 LEGS=4
run R3_live_lean_rep reconf PROFILE=lean T_SIM=360 LEGS=4
python3 rs_compare.py runs/R1_live_lean runs/R2_live_base rtf > runs/compare_rtf.txt 2>&1
python3 rs_compare.py runs/R1_live_lean runs/R3_live_lean_rep rep > runs/compare_rep.txt 2>&1
