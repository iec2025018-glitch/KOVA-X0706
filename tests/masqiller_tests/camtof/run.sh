#!/bin/bash
# run.sh <tag> <world.sdf> <driver.py> [launch extra...]   (domain 89; waits for a sim slot)
D=$HOME/swerve_metrics/masqiller_tests; B=$D/camtof; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG_=$1; SDF=$2; PY=$3; shift 3
SIM_GATE_RESERVE_MB=2000 $D/sim_gate.sh 3500 2 || exit 1
EXTRA_RES=$HOME/masqiller_models/fuel_test DOM=89 PART=camtof TAG=camtof_$TAG_ SENSORS=true LAUNCH_EXTRA="$*" \
  timeout 1500 $D/harness_yos.sh $B/$SDF masqiller_test 0 0 0.15 0 $B/$PY > $B/$TAG_.log 2>&1
echo "exit $?"; grep -E 'RESULT|Traceback|Error|exit' $B/$TAG_.log | head -30
grep -E 'side_drop|object_safety|Traceback' $D/logs/spawn_camtof_$TAG_.log | head -25
