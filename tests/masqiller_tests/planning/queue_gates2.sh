#!/bin/bash
# Gentle Yosemite gate (added by the coordinator, 11 Dec): separates navigation quality from the
# 330 rpm motor's 5-8 deg climb limit. Route found on the 1 m DEM (ground_z.f32, classes.u8, river,
# trunks from yosemite_core.sdf): spawn meadow (9.5,-6.5) heading 75 deg, 45 m, max along-slope 2.6 deg,
# cross-slope 3.3 deg, dry_meadow + forest_duff, no river, trunks > 30 m away. Runs after queue_gates.sh.
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" GOAL_TIMEOUT=200
PART=plan1 MODE=yosemite GOALS='10.7,-2.2;11.8,2.2;13.0,6.5;14.2,10.9;15.3,15.2;16.5,19.6;17.7,23.9;18.8,28.3;20.0,32.6;21.1,37.0' \
  ./run.sh gate_yosemite_gentle nav_test.py yosemite 9.5 -6.5 4.23 1.309
