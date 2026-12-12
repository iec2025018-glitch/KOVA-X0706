#!/bin/bash
# queue_rt3.sh (RT_GATES_12DEC.md): after gate_rt_island_330_g1: pad diagnosis on the island, then the inspection gates.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MODE=rubicon
IDEAL="cascade:=stages odom_tf:=false stability_guard:=true"
MOTOR="$IDEAL motor_model:=true motor_variant:=jgb37_520_12v_330rpm"
until grep -q "done gate_rt_island_330_g1\|WORLD DIED" results/gate_rt_island_330_g1.txt 2>/dev/null; do sleep 30; done
echo "$(date +%T) diag pad"
LAUNCH_EXTRA="$IDEAL" GOALS="-13.5,-9.0" SNAP_S=5 DIAG_GOAL_S=90 TEST_TIMEOUT=1500 ./run_rt.sh diag_rt_island_pad rt_diag.py island -5.5 -7.0 0.8 3.1416
export GOAL_TIMEOUT=200 TEST_TIMEOUT=6000
G=$(cat rt_goals_inspection.txt)
echo "$(date +%T) gate inspection ideal"; LAUNCH_EXTRA="$IDEAL" GOALS="$G" ./run_rt.sh gate_rt_inspection_ideal_g1 nav_test.py inspection
echo "$(date +%T) gate inspection 330"; LAUNCH_EXTRA="$MOTOR" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" GOALS="$G" ./run_rt.sh gate_rt_inspection_330_g1 nav_test.py inspection
echo "$(date +%T) queue_rt3 done"
