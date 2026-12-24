#!/bin/bash
# queue_local10.sh <R6 pid> <queue_L pid>: R6 -> comparisons -> Y2b v6 (rec_y2b.sh) -> (after L1/L2) shutdown fix -> h x3.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; R=$HOME/swerve_metrics/masqiller_tests/results; SRC=$HOME/ros2_ws/src
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 rs_compare.py runs/R5_live_lean_rep2 runs/R6_live_lean_rep3 rep56 > runs/compare_rep56.txt 2>&1
for r in R4_live_base R5_live_lean_rep2 R6_live_lean_rep3; do python3 rs_analyze.py runs/$r > runs/$r.analyze.txt 2>&1
  python3 -c "import json;print('$r',json.load(open('runs/$r/version.json'))['src_sha'])"; done > runs/src_sha_R456.txt 2>&1
DOM=52 nohup setsid ./live_info.sh Y2b_meadow_lean_v6 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
$HOME/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b.sh Y2b_meadow_lean_v6 > runs/Y2b_meadow_lean_v6.out 2>&1
f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
python3 rs_analyze.py runs/Y2b_meadow_lean_v6 > runs/Y2b_meadow_lean_v6.analyze.txt 2>&1
while kill -0 $2 2>/dev/null; do sleep 10; done
{ for pair in reconfig_policy.py:masqiller_reconfig/scripts stability_guard.py:masqiller_description/scripts imu_cov_fill.py:swerve_sim_env/scripts/roboterrain; do
    f=${pair%%:*}; dst=$SRC/${pair#*:}/$f
    if cmp -s $dst sdfix/$f; then cp -p $dst $R/$f.pre_shutdowntb; cp sdfix/$f.new $dst.tmp_sd; chmod --reference=$dst $dst.tmp_sd; mv $dst.tmp_sd $dst
      python3 -m py_compile $dst && echo "$(date +%T) fixed $dst"
    else echo "$(date +%T) SKIPPED $dst: changed since staging (merge by hand)"; fi
  done; } > runs/shutdownfix.txt 2>&1
for spec in "h1_yos yosemite_reconf" "h2_reconf reconf" "h3_yos_turn yosemite_reconf DEMO_TURN=1"; do
  set -- $spec; tag=$1 w=$2; shift 2
  env DOM=54 PROFILE=lean "$@" ./rs_startdemo.sh $tag $w > runs/$tag.out 2>&1
done
grep -H "RESULT\|ready=\|after stop\|leftover" runs/h*_*/result.txt > runs/h_summary.txt 2>&1
