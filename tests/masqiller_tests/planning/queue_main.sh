#!/bin/bash
# Stage C runs, strictly sequential (one sim at a time), each through sim_gate.sh inside harness.sh.
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done      # queue_elev.sh (climb10, ditch)
DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_slopes elev_test.py valid -2.0 8.75 0.12 0
DRIVE="0.2,0,13" EDGE_X=1.0 PART=plan1 ./run.sh elev_climb10b elev_test.py valid -1.0 5.0 0.12 0
DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_steps2 elev_test.py valid -2.0 -8.75 0.12 0
PART=plan1 FOOTPRINT_TEST=1 ./run.sh nav_terrain1 nav_test.py flat
PART=plan1 NAV_ARGS="terrain:=false footprint:=false" ./run.sh nav_base1 nav_test.py flat
PART=plan1 MAPNAME=flat_slam_a1m8 ./run.sh slam_a1m8_flat slam_test.py flat
PART=plan1 WALLED=1 MAPNAME=flat_walled_slam_a1m8 ./run.sh slam_a1m8_walled slam_test.py walled
