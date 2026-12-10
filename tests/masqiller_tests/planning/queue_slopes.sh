#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_slopes elev_test.py valid -2.0 8.75 0.12 0
