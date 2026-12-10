#!/bin/bash
# Step 3/4 nav runs after the elevation queue (each through sim_gate.sh inside harness.sh)
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
PART=plan1 FOOTPRINT_TEST=1 ./run.sh nav_terrain1 nav_test.py flat
PART=plan1 NAV_ARGS="terrain:=false footprint:=false" ./run.sh nav_base1 nav_test.py flat
