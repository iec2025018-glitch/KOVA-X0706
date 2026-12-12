#!/bin/bash
# queue_drvA2.sh: repeat of the real-motor drvA gate (variance check), after queue_drvA.sh logged DRVA_QUEUE_DONE.
# Domain 39 / plan2 only, one sim at a time; steer_hysteresis on through the environment, as queue_drvA.sh.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
log(){ echo "$(date +%T) $*"; }
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PLAN_DOMAIN=39 PART=plan2 MODE=rubicon TEST_TIMEOUT=10800
export GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
export MASQ_DRIVER_STEER_HYSTERESIS=1
log "waiting for DRVA_QUEUE_DONE"
until grep -q DRVA_QUEUE_DONE logs/queue_drvA.out 2>/dev/null; do sleep 60; done
log "real drvA2"
GOAL_TIMEOUT=120 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm" \
 ./run.sh gate_rubicon1_slope2planner_drvA2 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708
log "real drvA2 rc $?"
log DRVA2_DONE
