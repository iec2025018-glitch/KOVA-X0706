#!/bin/bash
# B4 elevation-map runs (sequential, each through sim_gate.sh inside harness.sh)
cd $HOME/swerve_metrics/masqiller_tests/planning
DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_slopes elev_test.py valid -2.0 8.75 0.12 0
DRIVE="0.2,0,13" EDGE_X=1.0 PART=plan1 ./run.sh elev_climb10 elev_test.py valid -1.0 5.0 0.12 0
DRIVE="0.2,0,20" EDGE_X=-0.6 PART=plan1 ./run.sh elev_ditch elev_test.py valid -2.0 -13.75 0.12 0
