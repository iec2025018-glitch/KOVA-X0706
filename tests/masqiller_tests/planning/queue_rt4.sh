#!/bin/bash
# queue_rt4.sh (RT_GATES_12DEC.md): supplementary island run with the ideal_planner overlay (PathAngleCritic + direction-
# aware planner, base limits; the "ideal" of the current Rubicon campaign) to test the blind-pad hypothesis. After queue_rt3.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MODE=rubicon GOAL_TIMEOUT=200 TEST_TIMEOUT=6000
until grep -q "queue_rt3 done" logs/queue_rt3.out 2>/dev/null; do sleep 30; done
echo "$(date +%T) gate island ideal_planner"
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" NAV_ARGS="motor_variant:=ideal_planner" GOALS="$(cat rt_goals_island.txt)" ./run_rt.sh gate_rt_island_idealplanner_g1 nav_test.py island
echo "$(date +%T) queue_rt4 done"
