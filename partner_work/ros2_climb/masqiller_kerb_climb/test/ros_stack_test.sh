#!/bin/bash
# ros_stack_test.sh <sim python> <kit> <swerve_driver.py> <lift_arbiter.py> <seed> <stops|hold|climb>...
# MuJoCo rover + the real driver + the real lift arbiter + kerb_climb node, then ros_check.py. The simulator drives /clock, at most in real time (a climb takes 3 to 4 minutes or more).
# Source ROS 2 and the workspace first. Uses its own ROS domain on this computer only, so it cannot reach a real rover. KERB_MM=40 changes the kerb.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
T=$(cd "$(dirname "$0")" && pwd); PY=$1; KIT=$2; DRV=$3; ARB=$4; SEED=$5; shift 5; O=${OUT:-$(mktemp -d)}; mkdir -p "$O"
python3 "$T/ros_fake_robot.py" "$PY" "$KIT" "${KERB_MM:-40}" "$SEED" > "$O/robot.log" 2>&1 & A=$!
MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd python3 "$DRV" --ros-args -p use_sim_time:=true > "$O/driver.log" 2>&1 & B=$!
python3 "$ARB" --ros-args -p base_height:=0.04 -p use_sim_time:=true > "$O/arbiter.log" 2>&1 & C=$!
"$(ros2 pkg prefix masqiller_kerb_climb)/lib/masqiller_kerb_climb/kerb_climb_node.py" --ros-args -p use_sim_time:=true > "$O/node.log" 2>&1 & D=$!
trap 'kill -TERM $A $B $C $D 2>/dev/null; sleep 1; kill -9 $A $B $C $D 2>/dev/null' EXIT
sleep 6; bad=0; for w in "$@"; do echo "== $w"; python3 "$T/ros_check.py" "$w" || bad=1; done; echo "logs: $O"; exit $bad
