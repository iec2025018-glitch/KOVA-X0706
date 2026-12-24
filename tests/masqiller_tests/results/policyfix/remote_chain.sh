#!/bin/bash
# policyfix final validation on laptop 2 (WSL) via run_remote.sh, one slot, course then Yosemite
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
until [ -f $HOME/remote_sim/READY ]; do sleep 20; done
echo "$(date +%T) READY"
P=/home/asus_kash/swerve_metrics/masqiller_tests/results/policyfix
for t in course_555c yos_555c; do case $t in yos*) W=yosemite_reconf;; *) W=reconf;; esac
  $HOME/remote_sim/run_remote.sh --id pf_$t --timeout 3600 --fetch $P/runs/$t -- \
    "cd $P && PF_MAPPER=live PF_WALL_S=2400 ./pf_run.sh $W $t $P/code_live4 /home/asus_kash/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml"
  echo "$(date +%T) $t rc=$?"; done
