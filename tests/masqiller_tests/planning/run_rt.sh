#!/bin/bash
# run_rt.sh <tag> <test.py> <world: maze|inspection|island|rubicon> [x y z yaw]   -> results/<tag>.txt
# 12 Dec: copy of run.sh for the RoboTerrain Nav2 gates (RT_GATES_12DEC.md); run.sh / harness.sh are not touched
# (another campaign executes them). Defaults: the swerve_sim_env worlds.yaml spawn of each world.
# Domain: PLAN_DOMAIN (default 43 here) + PART (default plan3); both exported so harness.sh and common.py see them.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
RT=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/roboterrain
TAG=$1; TEST=$2; WK=${3:-maze}
case $WK in
  maze) SDF=$RT/rt_maze.sdf; D="-2.0 0.0 0.25 1.5708";;
  inspection) SDF=$RT/rt_inspection.sdf; D="-19.5 -22.1 4.75 0.785";;
  island) SDF=$RT/rt_island.sdf; D="-6.2 -1.52 0.8 0.0";;
  rubicon) SDF=$RT/rt_rubicon.sdf; D="-6.5 -2.5 4.1 1.5708";;
  *) echo "world?"; exit 2;;
esac
set -- $1 $2 $3 ${4:-$(echo $D | cut -d' ' -f1)} ${5:-$(echo $D | cut -d' ' -f2)} ${6:-$(echo $D | cut -d' ' -f3)} ${7:-$(echo $D | cut -d' ' -f4)}
X=$4; Y=$5; Z=$6; YAW=$7
WN=$(grep -o "<world name=\"[^\"]*" $SDF | head -1 | cut -d\" -f2)
export TAG PART=${PART:-plan3} PLAN_DOMAIN=${PLAN_DOMAIN:-43} GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "$(date +%T) run_rt $TAG world $WK ($WN) spawn $X $Y $Z $YAW domain $PLAN_DOMAIN/$PART MODE=${MODE:-} NAV_ARGS=${NAV_ARGS:-} LAUNCH_EXTRA=${LAUNCH_EXTRA:-} LOC_ARGS=${LOC_ARGS:-} GOALS=${GOALS:-}" > $P/results/$TAG.cmd
./harness.sh $SDF $WN $X $Y $Z $YAW $P/$TEST > $P/results/$TAG.txt 2>&1; rc=$?
echo "rc=$rc $(grep -c '^REPORT' $P/results/$TAG.txt) report(s) in results/$TAG.txt"
