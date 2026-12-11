#!/bin/bash
# Resume the 3-wheel fault study after the stab101 queue (same ROS domain 101: must not overlap). fault_eval.json is resumable.
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
L=$HOME/swerve_metrics/masqiller_tests/stab101/fault_resume.log
until grep -q QUEUE_ALL_DONE $HOME/swerve_metrics/masqiller_tests/stab101/queue_all.log; do sleep 60; done
cd $HOME/swerve_metrics/research/fault_tolerant_3wheel/sim
TAG=fault3w_r2 TMO=9000 ./run_fault.sh; rc=$?; echo "$(date +%T) fault resume rc $rc" >> $L
