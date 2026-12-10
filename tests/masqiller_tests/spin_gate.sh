#!/bin/bash
# Live A/B of the driver's common steering gate (11 Dec), flat world, the user's fixed motor (jgb37_520_12v_330rpm +
# vnh5019, motor_model:=true). spin_gate_test.py switches common_steer_gate false -> true at runtime in one sim.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SDF=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
export DOM=92 PART=spingate SENSORS=false
$P/sim_gate.sh 5000 || exit 1
echo "$(date +%T) go"
TAG=spin_gate LAUNCH_EXTRA="motor_model:=true" timeout 1200 ./harness_w.sh $SDF masqiller_test 0 -3.5 0.12 0 spin_gate_test.py > results/spin_gate.txt 2>&1
echo "spin_gate: $(grep -o 'REPORT.*' results/spin_gate.txt || tail -3 results/spin_gate.txt)"
echo SPINGATE_DONE
