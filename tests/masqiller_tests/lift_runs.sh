#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
run() { local tag=$1; shift; TAG=$tag timeout 900 "$@" > results/$tag.txt 2>&1; echo "$tag done"; }
( export DOM=91 PART=lift1 SENSORS=false; TARGETS="0.08,0.0" HOLD=9 run lift_cascade ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 lift_test.py ) &
sleep 5; ( export DOM=92 PART=lift2 SENSORS=false LAUNCH_EXTRA="cascade:=false"; TARGETS="0.08,0.0" HOLD=9 run lift_nocascade ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 lift_test.py ) &
wait; echo LIFT_DONE
