#!/bin/bash
# run.sh <tag> <arena|maze>   env: GOALS RECONF GOAL_TIMEOUT
T=$HOME/swerve_metrics/masqiller_tests/planning_arena; cd $T; mkdir -p results
export PART=plan9 PLAN_DOMAIN=63 TAG=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 MEM_MIN=4500 SIM_GATE_RESERVE_MB=1500
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true"
if [ $2 = maze ]; then SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/roboterrain/rt_maze.sdf; POSE="-2.0 0.0 0.25 1.5708"
else python3 gen_arena.py; SDF=$T/plan_arena.sdf; POSE=${SPAWN:-"0 0 0.25 0"}; export ARENA=1; fi
[ "$NARROW" = 1 ] && export MASQ_NARROW_GAP=true
WN=$(grep -o "<world name=\"[^\"]*" $SDF | head -1 | cut -d\" -f2)
$HOME/swerve_metrics/masqiller_tests/planning/harness.sh $SDF $WN $POSE $T/arena_test.py > results/$1.txt 2>&1
