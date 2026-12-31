#!/bin/bash
# one light sim (flat world, no sensors, ~2.4 GB), queued behind the others
cd "$(dirname "$0")"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DOM=71 PART=chassisfb TAG=chassisfb WORLD=masqiller_test LAUNCH_EXTRA="chassis_feedback:=true"
../sim_gate.sh 3500 2 && timeout 900 ../harness_yos.sh ../flat_2ms.sdf masqiller_test 0 0 0.02 0 sim_check.py
