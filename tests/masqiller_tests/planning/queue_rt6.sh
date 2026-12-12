#!/bin/bash
# queue_rt6.sh (RT_GATES_12DEC.md): island slip diagnosis G1 -> G2 with a ground-truth track (ideal_planner overlay), after queue_rt5.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MODE=rubicon TEST_TIMEOUT=1500
until grep -q "queue_rt5 done" logs/queue_rt5.out 2>/dev/null; do sleep 30; done
echo "$(date +%T) diag slip"
LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" NAV_ARGS="motor_variant:=ideal_planner" GOALS="-5.5,-7.0" SNAP_S=5 DIAG_GOAL_S=150 ./run_rt.sh diag_rt_island_slip rt_diag.py island -2.0 -1.0 0.8 0.0
echo "$(date +%T) queue_rt6 done"
