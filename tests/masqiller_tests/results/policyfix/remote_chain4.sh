#!/bin/bash
# policyfix validation on laptop 2 (WSL): the course out AND back first (fits 4300M), then Yosemite out and back
# (llvmpipe gz needs > 4.9 GB there: 23:50 OOM at --mem 5000M -> 6500M, waits for the memory)
P=/home/asus_kash/swerve_metrics/masqiller_tests/results/policyfix
D=/home/asus_kash/swerve_metrics/masqiller_tests/planning/demo
cd $P; echo "$(date +%T) start"
$HOME/remote_sim/run_remote.sh --id pf_course_rev --timeout 6000 --fetch $P/runs/course_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=5600 ./pf_run.sh reconf course_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) course_rev rc=$?"
$HOME/remote_sim/run_remote.sh --id pf_yos_rev2 --mem 6500M --timeout 7000 --fetch $P/runs/yos_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=6600 ./pf_run.sh yosemite_reconf yos_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) yos_rev rc=$?"
