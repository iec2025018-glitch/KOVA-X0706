#!/bin/bash
# harness.sh <tag> <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# One headless world + masqiller in ROS_DOMAIN_ID 109 / GZ_PARTITION loc_<tag>, after the shared sim_gate.sh.
# Cleanup only by PID: processes whose /proc/<pid>/environ has exactly ROS_DOMAIN_ID=109 AND GZ_PARTITION=loc_<tag>.
# Env: LAUNCH_EXTRA (spawn args), MEM_MIN (MB, default 7500), TEST_TIMEOUT (s)
L=$HOME/swerve_metrics/masqiller_tests/loc; S=$L/logs; mkdir -p $S $L/results
TAG=$1; SDF=$2; WN=$3; X=$4; Y=$5; Z=$6; YAW=$7; shift 7
PART=loc_$TAG
ours() {  # PIDs in our domain + partition (exact env entries), never this shell
  for p in $(ls /proc | grep -E '^[0-9]+$'); do
    [ "$p" = "$$" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ) 2>/dev/null || continue
    grep -qx "ROS_DOMAIN_ID=109" <<< "$e" && grep -qx "GZ_PARTITION=$PART" <<< "$e" && echo $p
  done; }
cleanup() {
  Lp=$(ours); [ -z "$Lp" ] && return
  echo "cleanup (INT):" $Lp; kill -INT $Lp 2>/dev/null; sleep 8
  Lp=$(ours); [ -n "$Lp" ] && { echo "cleanup (KILL):" $Lp; kill -9 $Lp 2>/dev/null; sleep 1; }
}
trap 'cleanup; exit 130' INT TERM
[ -n "$(ours)" ] && { echo "leftover processes in domain 109/$PART:"; cleanup; }
~/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-7500} || exit 1
MEM=$(free -m | awk '/^Mem:/{print $7}'); SECONDS=0
echo "$(date +%T) start $TAG (mem $MEM)"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=109 GZ_PARTITION=$PART TAG ROS2CLI_NO_DAEMON=1
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+600)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  ${LAUNCH_EXTRA:-cascade:=stages odom_tf:=false} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN WORLD_SDF=$SDF timeout ${TEST_TIMEOUT:-3600} python3 "$@"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
exit $rc
