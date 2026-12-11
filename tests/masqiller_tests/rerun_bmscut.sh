#!/bin/bash
# Re-runs after the BMS-cut audit (11 Dec): fastsim rough Rubicon gz + lite comparison, then spin_gate.
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
L=$HOME/swerve_metrics/masqiller_tests/logs/rerun_bmscut.log
$HOME/swerve_metrics/fastsim/gz/run_rough.sh; rc=$?; echo "$(date +%T) run_rough rc $rc" >> $L
(cd $HOME/swerve_metrics/fastsim/lite && python3 rough_compare.py > results/rough_compare_rerun.out 2>&1); rc=$?; echo "$(date +%T) rough_compare rc $rc" >> $L
(cd $HOME/swerve_metrics/masqiller_tests && ./spin_gate.sh > logs/spin_gate2.log 2>&1); rc=$?; echo "$(date +%T) spin_gate rc $rc" >> $L
echo "$(date +%T) BMSCUT_RERUN_DONE" >> $L
