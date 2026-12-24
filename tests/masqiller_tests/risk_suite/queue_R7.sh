#!/bin/bash
# queue_R7.sh <queue_local10 pid>: after the h starts -> passage-exit fix install (rear-lidar agent's staged files, cmp-guarded,
# only with no gz server younger than 90 s) -> its unit test -> R7_passage_lean (reconf, lean, 4 legs, DOM 52).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; R=$HOME/swerve_metrics/masqiller_tests/results; D=$HOME/ros2_ws/src/masqiller_reconfig
while kill -0 $1 2>/dev/null; do sleep 10; done
young() { for p in $(pgrep -x gz-sim-main; pgrep -f "gz sim -r -s"); do [ "$(ps -o etimes= -p $p | tr -d ' ')" -lt 90 ] 2>/dev/null && return 0; done; return 1; }
while young; do sleep 10; done
{ ok=1; for f in reconfig_core reconfig_policy; do L=$D/scripts/$f.py
    if cmp -s $L $R/$f.py.pre_passage; then cp $R/$f.py.passage_staged $L.tmp && chmod --reference=$L $L.tmp && mv $L.tmp $L && python3 -m py_compile $L && echo "$(date +%T) installed $L"
    else echo "$(date +%T) CMP FAILED $L: not installed"; ok=0; fi; done
  [ $ok = 1 ] && cp $R/test_passage_exit.py.staged $D/test/test_passage_exit.py && echo "test copied"
  [ $ok = 1 ] && (cd $D/test && timeout 300 python3 -m pytest -q test_passage_exit.py 2>&1 | tail -n 3)
  echo "ok=$ok"; } > runs/passage_install.txt 2>&1
grep -q "ok=1" runs/passage_install.txt || exit 0
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R7_passage_lean reconf > runs/R7_passage_lean.out 2>&1
python3 rs_analyze.py runs/R7_passage_lean > runs/R7_passage_lean.analyze.txt 2>&1; python3 l_eval.py runs/R7_passage_lean > runs/R7_passage_lean.leval.txt 2>&1
