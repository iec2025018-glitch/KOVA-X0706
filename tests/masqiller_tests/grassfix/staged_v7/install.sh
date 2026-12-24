#!/bin/bash
# install the staged Y2b v7 vegetation_layer.py into ~/ros2_ws/src (symlink install). Only this one file changes (mapper with
# lift_compensation and reconfig_core stay as installed). Refuses if the target changed since staging or a gz-sim-main started
# < 90 s ago (a stack may be importing). Backup: ~/swerve_metrics/masqiller_tests/results/vegetation_layer.py.pre_v7
set -e
ST=$HOME/swerve_metrics/masqiller_tests/grassfix/staged_v7; R=$HOME/swerve_metrics/masqiller_tests/results
for p in $(ps -eo pid,args | awk '/[g]z-sim-main/{print $1}'); do
  e=$(ps -o etimes= -p $p | tr -d ' '); [ -n "$e" ] && [ "$e" -lt 90 ] && { echo "gz pid $p started ${e}s ago: wait"; exit 3; }
done
dst=$HOME/ros2_ws/src/masqiller_navigation/scripts/vegetation_layer.py
have=$(md5sum < $dst | cut -c1-32); [ "$have" = "c8ad9ebe952029af9edcdce9f01a7cc2" ] || { echo "$dst changed since staging: not installed"; exit 2; }
cp -p $dst $R/vegetation_layer.py.pre_v7; cp $ST/vegetation_layer.py $dst.tmp_v7; chmod --reference=$dst $dst.tmp_v7; mv $dst.tmp_v7 $dst
python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
date +%T
