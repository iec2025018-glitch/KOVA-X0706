#!/bin/bash
# install the staged Y2b v5 files into ~/ros2_ws/src (symlink install). Refuses if any target changed since staging or a
# gz-sim-main started < 90 s ago (a stack may be importing). Backups: ~/swerve_metrics/masqiller_tests/results/<file>.pre_v5
set -e
ST=$HOME/swerve_metrics/masqiller_tests/grassfix/staged_v5; R=$HOME/swerve_metrics/masqiller_tests/results
for p in $(ps -eo pid,args | awk '/[g]z-sim-main/{print $1}'); do
  e=$(ps -o etimes= -p $p | tr -d ' '); [ -n "$e" ] && [ "$e" -lt 90 ] && { echo "gz pid $p started ${e}s ago: wait"; exit 3; }
done
for pair in "vegetation_layer.py:masqiller_navigation/scripts:ccd7a2f9c7609e25e9a4a278ea229b82" "elevation_mapper.py:masqiller_navigation/scripts:26e90a9b3705343de886b72404427557" "reconfig_core.py:masqiller_reconfig/scripts:0fb1b16b76286a5a1169e06b6f80d689"; do
  f=${pair%%:*}; rest=${pair#*:}; d=${rest%%:*}; want=${rest#*:}; dst=$HOME/ros2_ws/src/$d/$f
  have=$(md5sum < $dst | cut -c1-32); [ "$have" = "$want" ] || { echo "$dst changed since staging: not installed"; exit 2; }
done
for pair in "vegetation_layer.py:masqiller_navigation/scripts" "elevation_mapper.py:masqiller_navigation/scripts" "reconfig_core.py:masqiller_reconfig/scripts"; do
  f=${pair%%:*}; d=${pair#*:}; dst=$HOME/ros2_ws/src/$d/$f
  cp -p $dst $R/$f.pre_v5; cp $ST/$f $dst.tmp_v5; chmod --reference=$dst $dst.tmp_v5; mv $dst.tmp_v5 $dst
  python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
done
date +%T
