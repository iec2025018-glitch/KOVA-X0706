#!/bin/bash
# queue_rt2.sh: RoboTerrain full gates island + inspection (RT_GATES_12DEC.md), after the diagnosis runs. One sim at a time.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GOAL_TIMEOUT=200 TEST_TIMEOUT=6000 MODE=rubicon
IDEAL="cascade:=stages odom_tf:=false stability_guard:=true"
MOTOR="$IDEAL motor_model:=true motor_variant:=jgb37_520_12v_330rpm"
for W in island inspection; do
  G=$(cat rt_goals_$W.txt)
  echo "$(date +%T) gate $W ideal"; LAUNCH_EXTRA="$IDEAL" GOALS="$G" ./run_rt.sh gate_rt_${W}_ideal_g1 nav_test.py $W
  echo "$(date +%T) gate $W 330"; LAUNCH_EXTRA="$MOTOR" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" GOALS="$G" ./run_rt.sh gate_rt_${W}_330_g1 nav_test.py $W
done
echo "$(date +%T) queue_rt2 done"
