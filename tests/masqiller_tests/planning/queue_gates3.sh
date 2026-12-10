#!/bin/bash
# Nav gates WITH the user's motor model (coordinator, 11 Dec). The planning queues launch with spawn's default
# motor_model:=false = ideal torque, so gate results are an upper bound. These repeat the two passable gates
# with the fixed JGB37-520 12V 330 rpm + VNH5019 model (motor_model.yaml defaults). Runs after queue_gates2.sh.
cd $HOME/swerve_metrics/masqiller_tests/planning
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 20; done
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true" GOAL_TIMEOUT=200
PART=plan1 MODE=yosemite GOALS='10.7,-2.2;11.8,2.2;13.0,6.5;14.2,10.9;15.3,15.2;16.5,19.6;17.7,23.9;18.8,28.3;20.0,32.6;21.1,37.0' \
  ./run.sh gate_yosemite_gentle_motor nav_test.py yosemite 9.5 -6.5 4.23 1.309
PART=plan1 MODE=rubicon GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0' \
  ./run.sh gate_rubicon1_motor nav_test.py rubicon -8.5 -1.0 4.3 1.5708
