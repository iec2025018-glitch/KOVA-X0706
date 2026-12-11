#!/bin/bash
# Re-run of gate_rubicon1 (11 Dec 06:45): it crashed at start (nav_test.py NameError TAG, fixed). Named queue_prio.sh on
# purpose: sim_sched gives it group-0 (SLAM+Nav2) priority, and queue_elev2.sh (same domain 88) waits while any
# "/bin/bash ./queue_prio.sh" runs. Starts only after the original planning queue (PID 7932) has exited.
while kill -0 7932 2>/dev/null; do sleep 30; done
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GOAL_TIMEOUT=200
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
grep -q "^REPORT" results/gate_rubicon1.txt 2>/dev/null || { echo "$(date +%T) gate_rubicon1 (rerun)"; LAUNCH_EXTRA="$GL" PART=plan1 MODE=rubicon GOALS=$R ./run.sh gate_rubicon1 nav_test.py rubicon -8.5 -1.0 4.3 1.5708; }
echo "$(date +%T) RERUN_DONE"
