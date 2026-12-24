#!/bin/bash
# queue_local7.sh <queue_local6 pid>: after R6 -> shutdown-traceback fix (main's request; atomic, backups results/<f>.pre_shutdowntb,
# only if the file is unchanged since staging) -> h: exhibition reliability, fresh start_demo x4 (yosemite x2, reconf, yosemite DEMO_TURN=1)
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; R=$HOME/swerve_metrics/masqiller_tests/results; SRC=$HOME/ros2_ws/src
while kill -0 $1 2>/dev/null; do sleep 10; done
{ for pair in reconfig_policy.py:masqiller_reconfig/scripts stability_guard.py:masqiller_description/scripts imu_cov_fill.py:swerve_sim_env/scripts/roboterrain; do
    f=${pair%%:*}; dst=$SRC/${pair#*:}/$f
    if cmp -s $dst sdfix/$f; then cp -p $dst $R/$f.pre_shutdowntb; cp sdfix/$f.new $dst.tmp_sd; chmod --reference=$dst $dst.tmp_sd; mv $dst.tmp_sd $dst
      python3 -m py_compile $dst && echo "$(date +%T) fixed $dst"
    else echo "$(date +%T) SKIPPED $dst: changed since staging (merge by hand)"; fi
  done; } > runs/shutdownfix.txt 2>&1
for spec in "h1_yos yosemite_reconf" "h2_yos yosemite_reconf" "h3_reconf reconf" "h4_yos_turn yosemite_reconf DEMO_TURN=1"; do
  set -- $spec; tag=$1 w=$2; shift 2
  env DOM=54 PROFILE=lean "$@" ./rs_startdemo.sh $tag $w > runs/$tag.out 2>&1
done
grep -h "RESULT\|ready=\|after stop\|leftover" runs/h*_*/result.txt > runs/h_summary.txt 2>&1
