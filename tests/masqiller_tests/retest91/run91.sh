#!/bin/bash
# run91.sh (copy of planning_arena/run65.sh, domain 91, results here) <tag> <probe|arena|maze>  env: POST(front|rear) NOISE(off|datasheet) GOALS NARROW FAR POLE SPAWN  (domain 73 only)
T=$HOME/swerve_metrics/masqiller_tests/planning_arena; cd $T; OUT=$HOME/swerve_metrics/masqiller_tests/retest91/planning
echo 800 > /proc/self/oom_score_adj
export PART=plan91 PLAN_DOMAIN=91 TAG=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 MEM_MIN=3500 SIM_GATE_RESERVE_MB=1200
export MASQILLER_LIDAR_POST=${POST:-front}
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true sensor_noise:=${NOISE:-off}"
if [ $2 = maze ]; then SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/roboterrain/rt_maze.sdf; P="-2.0 0.0 0.25 1.5708"
else python3 gen_arena.py; SDF=$T/plan_arena.sdf; P=${SPAWN:-"0 0 0.25 0"}; export ARENA=1; fi
[ "$NARROW" = 1 ] && export MASQ_NARROW_GAP=true
PY=$T/arena_test.py; [ $2 = probe ] && PY=$T/probe_front.py
WN=$(grep -o "<world name=\"[^\"]*" $SDF | head -1 | cut -d\" -f2)
$HOME/swerve_metrics/masqiller_tests/planning/harness.sh $SDF $WN $P $PY > $OUT/$1.txt 2>&1
