#!/bin/bash
# harness.sh <tag> <profile> [eval args]: one headless timing_arena sim + masqiller (domain 107, gz partition timing_<tag>)
# behind the shared memory gate. profile = spawn arg timing (off | passthrough | realistic | stress).
# Cleanup only by PID after checking /proc/<pid>/environ for BOTH our ROS_DOMAIN_ID and GZ_PARTITION (no pkill/pgrep -f).
# Env: SPAWN_EXTRA (more spawn args), VARIANTS, SCEN (see timing_eval.py), DROP (drop_sensors, default d435i,camera_rear,tof)
D=$HOME/swerve_metrics/research/timing_model; S=$D/logs; mkdir -p $S $D/data $D/results
TAG=$1; PROFILE=${2:-off}; shift 2
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=107 GZ_PARTITION=timing_$TAG TAG PROFILE
WN=timing_arena
export GZ_SIM_RESOURCE_PATH=$HOME/ros2_ws/install/masqiller_description/share
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
ours() { local p=$1; [ -r /proc/$p/environ ] || return 1
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=107" || return 1
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "GZ_PARTITION=timing_$TAG"; }
cleanup() {
  local L=""; for p in $(ls /proc | grep -E '^[0-9]+$'); do [ $p -ne $$ ] && ours $p && L="$L $p"; done
  [ -z "$L" ] && return; echo "cleanup:$L"; for p in $L; do kill -INT $p 2>/dev/null; done; sleep 6
  for p in $L; do ours $p && kill -9 $p 2>/dev/null; done; }
trap 'cleanup; exit 130' INT TERM
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
MEM=$(free -m | awk '/^Mem:/{print $7}')
echo "$(date +%T) start $TAG profile=$PROFILE (mem $MEM MB)"
setsid gz sim -r -s --headless-rendering $D/timing_arena.sdf > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=0 y:=-0.75 z:=0.12 yaw:=0 \
  odom_tf:=false drop_sensors:=${DROP:-d435i,camera_rear,tof} timing:=$PROFILE ${SPAWN_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge 6 ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/6"
timeout ${EVAL_TIMEOUT:-7200} python3 "${@:-$D/timing_eval.py}"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
exit $rc
