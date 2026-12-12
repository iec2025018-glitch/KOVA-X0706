#!/bin/bash
# queue_drvA.sh: DRIVER_FLIP_12DEC Gazebo validation of swerve_driver steer_hysteresis (drvA), ROS domain 39 / GZ
# partition plan2 only, one sim at a time, after bundle/planner_reruns.sh logged PLANNER_RERUNS_DONE.
# The new driver behaviour is switched on for these runs only, through the environment (the built-in default is off):
#   MASQ_DRIVER_STEER_HYSTERESIS=1   (swerve_driver.py reads it as the steer_hysteresis default)
# Gates use nav_trace.py (= nav_test.py unchanged + the trace recorder) so the wheel-request zero fraction can be
# compared with the p4trace / p6 / p9 traces. Then the regress quick suite (its own domain 100, via sim_gate).
P=$HOME/swerve_metrics/masqiller_tests/planning; cd $P
SUM=$HOME/swerve_metrics/bundle/planner_reruns_summary.txt
log(){ echo "$(date +%T) $*"; }
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PLAN_DOMAIN=39 PART=plan2 MODE=rubicon TEST_TIMEOUT=10800
export GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
export MASQ_DRIVER_STEER_HYSTERESIS=1
plan2_busy(){   # any gz / ros process of domain 39 + partition plan2 still alive?
  local d e
  for d in /proc/[0-9]*; do
    e=$(tr '\0' '\n' < $d/environ 2>/dev/null) || continue
    echo "$e" | grep -qx 'GZ_PARTITION=plan2' && echo "$e" | grep -qx 'ROS_DOMAIN_ID=39' && \
      tr '\0' ' ' < $d/cmdline 2>/dev/null | grep -qE 'gz sim|ros2 launch|nav_test|harness' && return 0
  done
  return 1
}
log "waiting for PLANNER_RERUNS_DONE"
until grep -q PLANNER_RERUNS_DONE $SUM 2>/dev/null; do sleep 60; done
while plan2_busy; do log "plan2 still busy"; sleep 60; done
res(){ grep -c '"status": "SUCCEEDED"' results/$1.txt 2>/dev/null; }
log "real drvA1"
GOAL_TIMEOUT=120 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm" \
 ./run.sh gate_rubicon1_slope2planner_drvA1 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708
log "real drvA1 rc $? succeeded $(res gate_rubicon1_slope2planner_drvA1)"
while plan2_busy; do sleep 30; done
log "ideal drvA1"
GOAL_TIMEOUT=200 NAV_ARGS="motor_variant:=ideal_planner" LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true" \
 ./run.sh gate_rubicon1_planner_ideal_drvA1 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708
log "ideal drvA1 rc $? succeeded $(res gate_rubicon1_planner_ideal_drvA1)"
while plan2_busy; do sleep 30; done
log "eta06 drvA1"
GOAL_TIMEOUT=240 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_eta06_planner" \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06" \
 ./run.sh gate_rubicon1_slope2planner_eta06_drvA1 nav_trace.py rubicon -8.5 -1.0 4.3 1.5708
log "eta06 drvA1 rc $? succeeded $(res gate_rubicon1_slope2planner_eta06_drvA1)"
while plan2_busy; do sleep 30; done
log "regress quick (steer_hysteresis on via env)"
cd $HOME/swerve_metrics/masqiller_tests/regress && ./run_regress.sh quick > $P/logs/regress_drvA1.out 2>&1
log "regress rc $? $(grep -m1 'verdict' $P/logs/regress_drvA1.out)"
log DRVA_QUEUE_DONE
