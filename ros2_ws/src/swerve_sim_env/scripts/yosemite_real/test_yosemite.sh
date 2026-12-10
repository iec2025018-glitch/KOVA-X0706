#!/bin/bash
# Headless Yosemite check: spawn on a named surface, measure RTF, drive straight, print JSON.
#   test_yosemite.sh <spawn> [speed] [duration_s] [extra launch args...]
#   spawns: meadow marsh sand forest trail road talus
# Runs in its own ROS domain / Gazebo partition / process group so it cannot disturb a
# simulation you already have open; only its own process group is stopped afterwards.
SP=${1:-meadow}; SPEED=${2:-0.6}; DUR=${3:-10.0}; shift; shift; shift
export ROS_DOMAIN_ID=${TEST_DOMAIN:-58} GZ_PARTITION=yos_test_$$
source /opt/ros/lyrical/setup.bash
source "$(dirname "$(readlink -f "$0")")/../../../../install/setup.bash" 2>/dev/null || source ~/ros2_ws/install/setup.bash
OUT=${TEST_LOGDIR:-$HOME/swerve_metrics/yosemite_tests}; mkdir -p "$OUT"
LOG=$OUT/launch_$SP.log
setsid ros2 launch swerve_sim_env sim.launch.py world:=yosemite gui:=false spawn:=$SP "$@" > "$LOG" 2>&1 &
LP=$!
sleep 1
PG=$(ps -o pgid= -p $LP | tr -d ' ')
cleanup(){ [ -n "$PG" ] && { kill -INT -"$PG" 2>/dev/null; sleep 4; kill -KILL -"$PG" 2>/dev/null; }; }
trap cleanup EXIT
for i in $(seq 1 240); do grep -q "Configured and activated scissor_controller" "$LOG" && break; sleep 1; done
echo "controllers active after ${i}s: $(grep -c 'Configured and activated' "$LOG")/4"
timeout 25 gz topic -e -t /world/yosemite_real/stats -n 60 2>/dev/null | grep real_time_factor \
  | awk '{s+=$2;n++} END{if(n) printf "RTF (robot idle) %.3f over %d samples\n", s/n, n}'
timeout $(( ${DUR%.*} * 25 + 120 )) ros2 run swerve_sim_env yosemite_drive_test.py \
  --ros-args -p speed:=$SPEED -p duration:=$DUR | tee "$OUT/drive_$SP.json"
