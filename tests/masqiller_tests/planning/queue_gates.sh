#!/bin/bash
# Stage C gates (after queue_main.sh): Rubicon and Yosemite meadow->talus, 10 goals each, stability_guard on.
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" GOAL_TIMEOUT=200
PART=plan1 MODE=rubicon GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0' \
  ./run.sh gate_rubicon1 nav_test.py rubicon -8.5 -1.0 4.3 1.5708
PART=plan1 MODE=yosemite GOALS='212.7,-17.9;208.9,-15.3;205.1,-12.7;201.3,-10.1;197.5,-7.5;193.7,-4.9;189.9,-2.3;186.1,0.3;182.3,2.9;178.5,5.5' \
  ./run.sh gate_yosemite1 nav_test.py yosemite 216.5 -20.5 11.15 2.54
