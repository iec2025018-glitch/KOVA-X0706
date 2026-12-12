#!/bin/bash
# queue_rt.sh: RoboTerrain gates after the maze (RT_GATES_12DEC.md). One sim at a time, domain 43 / plan3.
# Waits for gate_rt_maze_330_g1 to finish, then: smoke inspection + island (2 goals, ideal); a world's full gates run
# only if its smoke run produced >= 1 SUCCEEDED goal (else stop and leave it for analysis).
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GOAL_TIMEOUT=200 TEST_TIMEOUT=6000 MODE=rubicon
IDEAL="cascade:=stages odom_tf:=false stability_guard:=true"
MOTOR="$IDEAL motor_model:=true motor_variant:=jgb37_520_12v_330rpm"
until grep -q "done gate_rt_maze_330_g1\|WORLD DIED" results/gate_rt_maze_330_g1.txt 2>/dev/null; do sleep 30; done
smoke_ok() { grep -q '"status": "SUCCEEDED"' results/$1.txt; }
for W in inspection island; do
  G=$(cat rt_goals_$W.txt); G2=$(echo "$G" | cut -d';' -f1-2)
  echo "$(date +%T) smoke $W"; LAUNCH_EXTRA="$IDEAL" GOALS="$G2" TEST_TIMEOUT=1800 ./run_rt.sh smoke_rt_${W}_ideal nav_test.py $W
  smoke_ok smoke_rt_${W}_ideal || { echo "$(date +%T) smoke $W FAILED - skipping its gates"; continue; }
  echo "$(date +%T) gate $W ideal"; LAUNCH_EXTRA="$IDEAL" GOALS="$G" ./run_rt.sh gate_rt_${W}_ideal_g1 nav_test.py $W
  echo "$(date +%T) gate $W 330"; LAUNCH_EXTRA="$MOTOR" NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" GOALS="$G" ./run_rt.sh gate_rt_${W}_330_g1 nav_test.py $W
done
echo "$(date +%T) queue_rt done"
