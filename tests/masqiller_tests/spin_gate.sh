#!/bin/bash
# Live A/B of the driver's common steering gate (11 Dec), flat world, the user's fixed motor (jgb37_520_12v_330rpm +
# vnh5019, motor_model:=true). spin_gate_test.py switches common_steer_gate false -> true at runtime in one sim.
# spin_gate3 (11 Dec): motor-model metrics (fight = driven wheel while a module swings, servo / wheel / pack current,
# capped / limited, t80 + yaw at 2 / 3 / 5 s) over a 5 s window; harness_yos.sh (PID / environ cleanup, no pgrep).
# Usage: spin_gate.sh [TAG] (default spin_gate3) -> results/<TAG>.txt
P=$HOME/swerve_metrics/masqiller_tests; cd $P
TAG=${1:-spin_gate3}
SDF=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export DOM=92 PART=spingate_$TAG SENSORS=false
$P/sim_gate.sh 5000 || exit 1
echo "$(date +%T) go"
TAG=$TAG LAUNCH_EXTRA="motor_model:=true" timeout 1500 ./harness_yos.sh $SDF masqiller_test 0 -3.5 0.12 0 spin_gate_test.py > results/$TAG.txt 2>&1
rc=$?
echo "$(date +%T) $TAG rc=$rc: $(grep -o 'REPORT.*' results/$TAG.txt | cut -c1-400 || tail -3 results/$TAG.txt)"
echo SPINGATE_DONE
