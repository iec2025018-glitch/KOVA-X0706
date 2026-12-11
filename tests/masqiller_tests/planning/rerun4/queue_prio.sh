#!/bin/bash
# Rubicon motor gates with the motor-aware slope overlay (nav.launch.py motor_variant:=..., agent 11 Dec 13:15).
# Validates planning/slope_limits: eta0.6 goal 4 should detour or fail fast (not roll back); eta0.297 expects fast
# "no path" where grades exceed ~2-3 deg. Named queue_prio.sh for group-0 priority.
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GOAL_TIMEOUT=200
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
for V in jgb37_520_12v_330rpm_eta06 jgb37_520_12v_330rpm; do
  T=gate_rubicon1_slope_$V
  grep -q "^REPORT" results/$T.txt 2>/dev/null && continue
  echo "$(date +%T) $T"
  NAV_ARGS="motor_variant:=$V" TEST_TIMEOUT=10800 LAUNCH_EXTRA="$GL motor_model:=true motor_variant:=$V" PART=plan1 MODE=rubicon GOALS=$R ./run.sh $T nav_test.py rubicon -8.5 -1.0 4.3 1.5708
  rc=$?; echo "$(date +%T) $T rc $rc"
done
echo "$(date +%T) RERUN4_DONE"
