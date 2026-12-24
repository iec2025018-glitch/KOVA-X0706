#!/bin/bash
# after the Yosemite job (runner pid $1): requeue the course out-and-back (its 23:58 run died in the WSL-restart HOLD)
P=/home/asus_kash/swerve_metrics/masqiller_tests/results/policyfix
D=/home/asus_kash/swerve_metrics/masqiller_tests/planning/demo
cd $P; while kill -0 $1 2>/dev/null; do sleep 15; done; echo "$(date +%T) yos runner done"
$HOME/remote_sim/run_remote.sh --id pf_course_rev2 --timeout 6000 --fetch $P/runs/course_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=5600 ./pf_run.sh reconf course_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) course_rev rc=$?"
