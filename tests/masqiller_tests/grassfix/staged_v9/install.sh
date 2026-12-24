#!/bin/bash
# install staged v9 ON TOP OF v8 (rear-camera colour for the L2 hits, opt-in: mapper param veg_rear_colour, default false)
#   masqiller_navigation/scripts/vegetation_layer.py   rear counts nc_r/nv_r, rear_colour_flags (occlusion), rear confirmation
#   masqiller_navigation/scripts/elevation_mapper.py   veg_rear_* params, /camera_rear subscriptions only when enabled
#   swerve_sim_env/launch/spawn_masqiller.launch.py     sensor_res:=prefix:WxH (default empty = URDF sizes)
# Refuses if a target is not the expected v8 / current file, or a gz-sim-main started < 90 s ago.
# Symlink install: no colcon build needed (launch + scripts are symlinked). Backups: ~/swerve_metrics/masqiller_tests/results/<file>.pre_v9
set -e
ST=$HOME/swerve_metrics/masqiller_tests/grassfix/staged_v9; R=$HOME/swerve_metrics/masqiller_tests/results
N=$HOME/ros2_ws/src/masqiller_navigation/scripts; L=$HOME/ros2_ws/src/swerve_sim_env/launch
for p in $(ps -eo pid,args | awk '/[g]z-sim-main/{print $1}'); do
  e=$(ps -o etimes= -p $p | tr -d ' '); [ -n "$e" ] && [ "$e" -lt 90 ] && { echo "gz pid $p started ${e}s ago: wait"; exit 3; }
done
for pair in "$N/vegetation_layer.py:604fe6f26c327d102408a20b424024cc" "$N/elevation_mapper.py:236fb3afe671261fb1e0238b58e7a823" \
            "$L/spawn_masqiller.launch.py:d74e82a15cd316b75dbc037decb66ae5"; do
  dst=${pair%%:*}; want=${pair#*:}
  have=$(md5sum < $dst | cut -c1-32); [ "$have" = "$want" ] || { echo "$dst is $have, expected $want (v8 not installed / changed): not installed"; exit 2; }
done
for dst in $N/vegetation_layer.py $N/elevation_mapper.py $L/spawn_masqiller.launch.py; do
  f=$(basename $dst)
  cp -p $dst $R/$f.pre_v9; cp $ST/$f $dst.tmp_v9; chmod --reference=$dst $dst.tmp_v9; mv $dst.tmp_v9 $dst
  python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
done
date +%T
