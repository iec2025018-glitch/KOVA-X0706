#!/bin/bash
# Coordinator gates (11 Dec), replaces queue_gates2.sh + queue_gates3.sh. Waits until NO planning queue
# (queue_elev / queue_main / queue_gates) is running, by command line, not by PID: the planning agent rebuilds
# its queues with new PIDs, which released the old PID chain early and put two plan1 runs in parallel.
#  1. gate_yosemite_gentle: 45 m DEM-chosen route (max 2.6/3.3 deg), ideal motors (same as the agent's gates)
#  2. gate_yosemite_gentle_motor, gate_rubicon1_motor: same with the fixed 330 rpm + VNH5019 motor_model
cd $HOME/swerve_metrics/masqiller_tests/planning
busy() { ps -eo args= | grep -qxE '/bin/bash \./queue_(elev|main|gates)\.sh'; }
while busy; do sleep 30; done; sleep 60; while busy; do sleep 30; done
G='10.7,-2.2;11.8,2.2;13.0,6.5;14.2,10.9;15.3,15.2;16.5,19.6;17.7,23.9;18.8,28.3;20.0,32.6;21.1,37.0'
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
export GOAL_TIMEOUT=200
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" PART=plan1 MODE=yosemite GOALS=$G \
  ./run.sh gate_yosemite_gentle nav_test.py yosemite 9.5 -6.5 4.23 1.309
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true" PART=plan1 MODE=yosemite GOALS=$G \
  ./run.sh gate_yosemite_gentle_motor nav_test.py yosemite 9.5 -6.5 4.23 1.309
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true" PART=plan1 MODE=rubicon GOALS=$R \
  ./run.sh gate_rubicon1_motor nav_test.py rubicon -8.5 -1.0 4.3 1.5708
echo GATES23_DONE
