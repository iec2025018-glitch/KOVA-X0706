#!/bin/bash
# diagnosis runs (RT_GATES_12DEC.md): terrain-stack snapshots at the inspection and island spawns + goal 1, ideal config
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
export PLAN_DOMAIN=43 PART=plan3 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TEST_TIMEOUT=1500 MODE=rubicon
export LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" SNAP_S=10 DIAG_GOAL_S=90
until grep -q "done smoke_rt_island_ideal\|WORLD DIED" results/smoke_rt_island_ideal.txt 2>/dev/null; do sleep 15; done
GOALS="-19.7,-19.8" ./run_rt.sh diag_rt_inspection rt_diag.py inspection
GOALS="-2.0,-1.0" ./run_rt.sh diag_rt_island rt_diag.py island
echo "$(date +%T) diag done"
