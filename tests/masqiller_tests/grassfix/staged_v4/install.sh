#!/bin/bash
# install the staged Y2b v4 files into ~/ros2_ws/src (symlink install: live for new processes). Refuses while R5 runs
# unless FORCE=1. Backups: ~/swerve_metrics/masqiller_tests/results/<file>.pre_v4
set -e
ST=$HOME/swerve_metrics/masqiller_tests/grassfix/staged_v4; R=$HOME/swerve_metrics/masqiller_tests/results
[ -f $HOME/swerve_metrics/masqiller_tests/risk_suite/runs/R5_live_lean_rep2/summary.json ] || [ "${FORCE:-0}" = 1 ] || { echo "R5 not finished (no summary.json); FORCE=1 to override"; exit 1; }
for pair in "vegetation_layer.py:masqiller_navigation/scripts:88517c2f84784ae3e7b4110843a2ea33" "reconfig_core.py:masqiller_reconfig/scripts:a0a4ed572aed8d38cace785aa56e10c9"; do
  f=${pair%%:*}; rest=${pair#*:}; d=${rest%%:*}; want=${rest#*:}; dst=$HOME/ros2_ws/src/$d/$f
  have=$(md5sum < $dst | cut -c1-32)
  [ "$have" = "$want" ] || { echo "$dst changed since staging ($have != $want): not installed, merge by hand"; exit 2; }
  cp -p $dst $R/$f.pre_v4; cp $ST/$f $dst.tmp_v4; chmod --reference=$dst $dst.tmp_v4; mv $dst.tmp_v4 $dst
  python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
done
