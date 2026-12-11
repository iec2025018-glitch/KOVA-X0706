#!/bin/bash
# run.sh <tag> <test.py> <world: flat|valid|rubicon> [x y z yaw]   -> results/<tag>.txt
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
TAG=$1; TEST=$2; WK=${3:-flat}; X=${4:-0}; Y=${5:--3.5}; Z=${6:-0.12}; YAW=${7:-0}
case $WK in
  flat) SDF=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf; WN=masqiller_test;;
  valid) SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf; WN=validation_courses;;
  walled) SDF=$P/flat_walled.sdf; WN=$(grep -o "<world name=\"[^\"]*" $SDF | cut -d\" -f2);;
  yosemite) SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/yosemite_real/yosemite_core.sdf; WN=yosemite_core;;
  rubicon) SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/roboterrain/rt_rubicon.sdf; WN=challenge;;
  *) echo "world?"; exit 2;;
esac
export TAG PART=${PART:-plan1}
./harness.sh $SDF $WN $X $Y $Z $YAW $P/$TEST > $P/results/$TAG.txt 2>&1; rc=$?
echo "rc=$rc $(grep -c '^REPORT' $P/results/$TAG.txt) report(s) in results/$TAG.txt"
