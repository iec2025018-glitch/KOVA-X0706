#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
PART=plan1 MAPNAME=flat_slam_a1m8 ./run.sh slam_a1m8_flat slam_test.py flat
PART=plan1 WALLED=1 MAPNAME=flat_walled_slam_a1m8 ./run.sh slam_a1m8_walled slam_test.py walled
