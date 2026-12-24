#!/bin/bash
# install staged v9 ON TOP OF v8 (rear-camera colour for the L2 hits, opt-in: mapper param veg_rear_colour, default false)
#   masqiller_navigation/scripts/vegetation_layer.py   rear counts nc_r/nv_r, rear_colour_flags (occlusion), rear confirmation
#   masqiller_navigation/scripts/elevation_mapper.py   veg_rear_* params, /camera_rear subscriptions only when enabled
#   swerve_sim_env/launch/spawn_masqiller.launch.py     sensor_res:=prefix:WxH (default empty = URDF sizes)
# Install order (25 Dec 07:17): codefix_staged -> staged_v8 -> staged_v9. The launch guard is the CODEFIX version (ddcad323:
# electronics arg + motor_variant to the safety nodes); v9 only adds sensor_res on top of it.
# Refuses if a target is not the expected v8 / codefix file, or a gz-sim-main started < 90 s ago.
#   ./install.sh --check   guards only, nothing written.   Paths are under $HOME (HOME=<tmp tree> for a dry run).
# Symlink install: no colcon build needed (launch + scripts are symlinked). Backups: ~/swerve_metrics/masqiller_tests/results/<file>.pre_v9
set -e
ST=$(cd "$(dirname "$0")" && pwd); R=$HOME/swerve_metrics/masqiller_tests/results
N=$HOME/ros2_ws/src/masqiller_navigation/scripts; L=$HOME/ros2_ws/src/swerve_sim_env/launch
for p in $(ps -eo pid,args | awk '/[g]z-sim-main/{print $1}'); do
  e=$(ps -o etimes= -p $p | tr -d ' '); [ -n "$e" ] && [ "$e" -lt 90 ] && { echo "gz pid $p started ${e}s ago: wait"; exit 3; }
done
for pair in "$N/vegetation_layer.py:604fe6f26c327d102408a20b424024cc" "$N/elevation_mapper.py:236fb3afe671261fb1e0238b58e7a823" \
            "$L/spawn_masqiller.launch.py:ddcad323307d47fbe765fe2a7123b30a"; do
  dst=${pair%%:*}; want=${pair#*:}
  have=$(md5sum < $dst | cut -c1-32); [ "$have" = "$want" ] || { echo "$dst is $have, expected $want (v8 / codefix not installed, or changed): not installed"; exit 2; }
done
[ "${1:-}" = --check ] && { echo "checks OK (nothing written)"; exit 0; }
for dst in $N/vegetation_layer.py $N/elevation_mapper.py $L/spawn_masqiller.launch.py; do
  f=$(basename $dst)
  mkdir -p $R; cp -p $dst $R/$f.pre_v9; cp $ST/$f $dst.tmp_v9; chmod --reference=$dst $dst.tmp_v9; mv $dst.tmp_v9 $dst
  python3 -m py_compile $dst && echo "installed $dst ($(md5sum < $dst | cut -c1-12))"
done
date +%T
