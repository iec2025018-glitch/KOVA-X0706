#!/bin/bash
# queue_mawnav3.sh: motor-aware nav final config (heading lock, stall memory off; MOTOR_AWARE_NAV_12DEC.md):
# real repeat (maw3) -> eta06 (maw_eta06_1) -> real repeat (maw4). Domain 39 / plan2, one sim at a time, drvA on.
# Settings copied from queue_drvA.sh / queue_drvA2.sh.
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
log(){ echo "$(date +%T) $*"; }
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PLAN_DOMAIN=39 PART=plan2 MODE=rubicon TEST_TIMEOUT=10800
export GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
export MASQ_DRIVER_STEER_HYSTERESIS=1
real(){ GOAL_TIMEOUT=120 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm" \
 ./run.sh $1 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708; log "$1 rc $?"; }
eta06(){ GOAL_TIMEOUT=240 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_eta06_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06" \
 ./run.sh $1 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708; log "$1 rc $?"; }
log start; real gate_rubicon1_slope2planner_maw3
eta06 gate_rubicon1_slope2planner_eta06_maw1
real gate_rubicon1_slope2planner_maw4
log MAW3_QUEUE_DONE
