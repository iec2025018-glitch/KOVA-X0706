#!/bin/bash
# queue_mawnav1.sh: motor-aware nav (MOTOR_AWARE_NAV_12DEC.md) run 1: real-motor Rubicon gate with the heading-lock
# _planner overlay, drvA on. Domain 39 / plan2, one sim; settings copied from queue_drvA2.sh.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
log(){ echo "$(date +%T) $*"; }
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PLAN_DOMAIN=39 PART=plan2 MODE=rubicon TEST_TIMEOUT=10800
export GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
export MASQ_DRIVER_STEER_HYSTERESIS=1
TAG=${1:-gate_rubicon1_slope2planner_maw1}
log "real $TAG"
GOAL_TIMEOUT=120 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm" \
 ./run.sh $TAG nav_trace.py rubicon -8.5 -1.0 4.3 1.5708
log "real $TAG rc $?"
log MAW_DONE $TAG
