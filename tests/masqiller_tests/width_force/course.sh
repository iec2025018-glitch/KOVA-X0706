#!/bin/bash
# course.sh <tag> <limit_N | default> : reconf course with the width log
cd $(dirname $(realpath $0))
T=$1; L=$2; W=$PWD; RS=$HOME/swerve_metrics/masqiller_tests/risk_suite
export DOM=81 MEM_MIN=3500 MAXSIMS=2 LEGS=0 T_SIM=220 T_WALL=2400 WINDOWS=0
if [ $L != default ]; then export SPAWN_EXTRA="width_effort:=$L" NC_EXPECT=5; else unset SPAWN_EXTRA; export NC_EXPECT=6; fi
( source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=81 GZ_PARTITION=test81_$T ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  exec setsid python3 $W/wlog.py $W/$T.csv ) > $W/$T.wlog 2>&1 &
sleep 2
./rs_run_w.sh $T reconf > $T.out 2>&1
for p in $(ps -u $USER -o pid=); do e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=81 <<< "$e" && grep -qx GZ_PARTITION=test81_$T <<< "$e" && grep -q wlog.py <<< "$(tr '\0' ' ' < /proc/$p/cmdline)" && kill $p; done
