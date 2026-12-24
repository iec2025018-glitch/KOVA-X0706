#!/bin/bash
# install staged v8 (vegetation_layer.py: memory ground-min / proportional tolerance / vegetation-zone rule + solid memory;
# elevation_mapper.py: cloud_zalign_base_db 0.01) into ~/ros2_ws/src (symlink install). Refuses if a target changed since
# staging or a gz-sim-main started < 90 s ago. Backups: ~/swerve_metrics/masqiller_tests/results/<file>.pre_v8
set -e
ST=$HOME/swerve_metrics/masqiller_tests/grassfix/staged_v8; R=$HOME/swerve_metrics/masqiller_tests/results
for p in $(ps -eo pid,args | awk '/[g]z-sim-main/{print $1}'); do
  e=$(ps -o etimes= -p $p | tr -d ' '); [ -n "$e" ] && [ "$e" -lt 90 ] && { echo "gz pid $p started ${e}s ago: wait"; exit 3; }
done
for pair in "vegetation_layer.py:77bac95cc8f1d9c5759b651a38e81318" "elevation_mapper.py:3196c40b903e25193f2e117eaf1c6ebd"; do
  f=${pair%%:*}; want=${pair#*:}; dst=$HOME/ros2_ws/src/masqiller_navigation/scripts/$f
  have=$(md5sum < $dst | cut -c1-32); [ "$have" = "$want" ] || { echo "$dst changed since staging: not installed"; exit 2; }
done
for f in vegetation_layer.py elevation_mapper.py; do
  dst=$HOME/ros2_ws/src/masqiller_navigation/scripts/$f
  cp -p $dst $R/$f.pre_v8; cp $ST/$f $dst.tmp_v8; chmod --reference=$dst $dst.tmp_v8; mv $dst.tmp_v8 $dst
  python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
done
date +%T
