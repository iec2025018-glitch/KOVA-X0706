#!/bin/bash
# gate_rubicon1_motor06: same route with the eta 0.6 motor band (the eta 0.297 run descended into the dip at
# (-6.5, 0) and could not climb back west: 3/10). Named queue_prio.sh for group-0 priority (see rerun/).
while kill -0 431689 2>/dev/null; do sleep 30; done
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GOAL_TIMEOUT=200
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
grep -q "^REPORT" results/gate_rubicon1_motor06.txt 2>/dev/null || { echo "$(date +%T) gate_rubicon1_motor06"; TEST_TIMEOUT=10800 LAUNCH_EXTRA="$GL motor_model:=true motor_variant:=jgb37_520_12v_330rpm_eta06" PART=plan1 MODE=rubicon GOALS=$R ./run.sh gate_rubicon1_motor06 nav_test.py rubicon -8.5 -1.0 4.3 1.5708; }
echo "$(date +%T) RERUN3_DONE"
