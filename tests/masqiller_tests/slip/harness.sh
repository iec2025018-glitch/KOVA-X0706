#!/bin/bash
# harness.sh <tag> <test.py> [args]: one headless validation_courses sim + masqiller (domain 87, gz partition slip_<tag>)
# after the memory gate (>= 7500 MB available). Cleanup only by PID, after checking /proc/<pid>/environ for BOTH our
# ROS_DOMAIN_ID and GZ_PARTITION (no pkill/pgrep -f). Env: LAUNCH_EXTRA (spawn args), SENSORS, X Y Z YAW (spawn pose)
D=$HOME/swerve_metrics/masqiller_tests/slip; S=$D/logs; mkdir -p $S $D/results
TAG=$1; shift
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=87 GZ_PARTITION=slip_$TAG TAG
WN=validation_courses
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
SDF=$SH/worlds/validation/validation_courses.sdf
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
ours() { local p=$1; [ -r /proc/$p/environ ] || return 1
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=87" || return 1
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "GZ_PARTITION=slip_$TAG"; }
cleanup() {
  local L=""; for p in $(ls /proc | grep -E '^[0-9]+$'); do [ $p -ne $$ ] && ours $p && L="$L $p"; done
  [ -z "$L" ] && return; echo "cleanup:$L"; for p in $L; do kill -INT $p 2>/dev/null; done; sleep 6
  for p in $L; do ours $p && kill -9 $p 2>/dev/null; done; }
while true; do
  MEM=$(free -m | awk '/^Mem:/{print $7}'); GPU=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
  [ "$MEM" -ge ${MEMGATE:-7500} ] && [ "$GPU" -ge 700 ] && break
  echo "$(date +%T) waiting: mem avail $MEM MB, gpu free $GPU MB"; sleep 60
done
echo "$(date +%T) start $TAG (mem $MEM, gpu $GPU)"
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=${X:-0} y:=${Y:-0} z:=${Z:-0.12} yaw:=${YAW:-0} \
  sensors:=${SENSORS:-true} odom_tf:=false drop_sensors:=d435i,lidar_l2 ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
timeout 3000 python3 "$@"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
exit $rc
