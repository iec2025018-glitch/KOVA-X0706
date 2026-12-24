#!/bin/bash
# policyfix final validation on laptop 2 (WSL): Yosemite out AND back (return leg reversing, like Y3), then the course
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
until [ -f $HOME/remote_sim/READY ]; do sleep 20; done
echo "$(date +%T) READY"
P=/home/asus_kash/swerve_metrics/masqiller_tests/results/policyfix
D=/home/asus_kash/swerve_metrics/masqiller_tests/planning/demo
$HOME/remote_sim/run_remote.sh --id pf_yos_rev --timeout 4000 --fetch $P/runs/yos_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=3600 ./pf_run.sh yosemite_reconf yos_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) yos_rev rc=$?"
$HOME/remote_sim/run_remote.sh --id pf_course_rev --timeout 3000 --fetch $P/runs/course_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=2700 ./pf_run.sh reconf course_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) course_rev rc=$?"
