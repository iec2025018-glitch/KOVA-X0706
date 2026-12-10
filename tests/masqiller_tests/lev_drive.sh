#!/bin/bash
# levelling while driving slowly (Rubicon 11 deg slope), one sim at a time, waits for free memory.
# usage: ./lev_drive.sh [case ...]   cases: off old new sprint width (default: all five)
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 60; done; }
run() { local tag=$1; shift; waitmem; echo "$(date +%T) start $tag"; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1
        echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || echo NO REPORT)"; }
export DOM=86 PART=levdrive LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2"
for c in ${@:-off old new sprint width}; do
  case $c in
    off)    LEV=off CASE=slow run ld_off ./harness_w.sh $RUB lev_drive.py ;;
    old)    LEV=on LEVP="drive_level_speed:=0.0" CASE=slow run ld_old${SUF:-} ./harness_w.sh $RUB lev_drive.py ;;
    new)    LEV=on LEVP="${NEWP:-}" CASE=slow run ld_new${SUF:-} ./harness_w.sh $RUB lev_drive.py ;;
    sprint) LEV=on LEVP="${NEWP:-}" CASE=sprint run ld_sprint${SUF:-} ./harness_w.sh $RUB lev_drive.py ;;
    width)  LEV=on LEVP="${NEWP:-}" CASE=width run ld_width${SUF:-} ./harness_w.sh $RUB lev_drive.py ;;
  esac
done
echo LEVDRIVE_DONE
