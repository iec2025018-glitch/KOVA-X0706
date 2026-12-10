#!/bin/bash
# A4 add-on: Rubicon real-time factor, ODE vs Bullet contact checker, after rtf2 on a quiet machine
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
until grep -q RTF2_DONE results_rtf2.log 2>/dev/null; do sleep 60; done
export DOM=84 PART=rtfb
run() { local tag=$1; shift; TAG=$tag timeout 900 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt) load $(cut -d' ' -f1 /proc/loadavg)"; }
CASE=rubicon_ode run rtf3_rub_ode ./harness_w.sh $P/rubicon_ode.sdf challenge -6.5 -2.5 4.1 1.5708 rtf.py
CASE=rubicon_bullet run rtf3_rub_bullet ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 rtf.py
echo RTF3_DONE
