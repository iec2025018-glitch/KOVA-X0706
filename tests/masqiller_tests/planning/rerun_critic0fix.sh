#!/bin/bash
# 11 Dec: eta0.297 critic gate with the critic0fix params (min_speed 0.005, step 5, downhill_free 2.5). Waits for the
# redo queue (shares the planning ROS domain with its eta06_b4 gate).
D=$HOME/swerve_metrics/bundle/redo_20261211_183126/summary.txt
until grep -q "REDO_DONE$" $D 2>/dev/null; do sleep 60; done
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "$(date +%T) start gate_rubicon1_slope2critic_b4fix"
GOAL_TIMEOUT=120 NAV_ARGS="motor_variant:=jgb37_520_12v_330rpm_critic" TEST_TIMEOUT=10800 \
 LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=jgb37_520_12v_330rpm" \
 PART=plan1 MODE=rubicon GOALS='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0' \
 ./run.sh gate_rubicon1_slope2critic_b4fix nav_test.py rubicon -8.5 -1.0 4.3 1.5708
rc=$?; echo "$(date +%T) critic0fix rc $rc"
