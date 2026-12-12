#!/bin/bash
# queue_rt5.sh (RT_GATES_12DEC.md): optional eta06 what-if on the most motor-limited world (inspection), after queue_rt4.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MODE=rubicon GOAL_TIMEOUT=200 TEST_TIMEOUT=6000
until grep -q "queue_rt4 done" logs/queue_rt4.out 2>/dev/null; do sleep 30; done
echo "$(date +%T) gate inspection eta06"
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_eta06_planner" GOALS="$(cat rt_goals_inspection.txt)" ./run_rt.sh gate_rt_inspection_eta06_g1 nav_test.py inspection
echo "$(date +%T) queue_rt5 done"
