#!/bin/bash
# after the course job (runner pid $1): Yosemite out and back on laptop 2 with --mem 7000M (coordinator 23:55)
P=/home/asus_kash/swerve_metrics/masqiller_tests/results/policyfix
D=/home/asus_kash/swerve_metrics/masqiller_tests/planning/demo
cd $P; while kill -0 $1 2>/dev/null; do sleep 15; done; echo "$(date +%T) course runner done"
$HOME/remote_sim/run_remote.sh --id pf_yos_rev2 --mem 7000M --timeout 7000 --fetch $P/runs/yos_rev -- \
  "cd $P && PF_MAPPER=live PF_LAPS=pf_laps2.py PF_LEGS=2 PF_WALL_S=6600 ./pf_run.sh yosemite_reconf yos_rev $P/code_live4 $D/reconf_demo.yaml"
echo "$(date +%T) yos_rev rc=$?"
