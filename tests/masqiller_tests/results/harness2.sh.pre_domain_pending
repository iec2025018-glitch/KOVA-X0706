#!/bin/bash
# harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# One headless world + masqiller in ROS_DOMAIN_ID 111 / GZ_PARTITION reconf_<TAG>, after the shared sim_gate.sh.
# Cleanup only by PID: processes whose /proc/<pid>/environ holds exactly ROS_DOMAIN_ID=111 AND GZ_PARTITION=reconf_<TAG>.
# No pkill / pgrep -f. Env: TAG (required), SENSORS, LAUNCH_EXTRA ("arg:=v ..."), MEM_MIN (MB, default 7500)
D=$HOME/swerve_metrics/research/reconfig_bt; S=$D/logs; mkdir -p $S $D/results
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
[ -n "$TAG" ] || { echo "TAG required"; exit 2; }
# RECONF_DOMAIN (11 Dec, mix3): default 111 as before. 111 puts the Fast DDS ports at 35150+, inside the Linux
# ephemeral range (32768-60999; ROS docs: use 0-101 on Linux); mix4 uses an unused safe domain.
DOM=${RECONF_DOMAIN:-111}; PART=reconf_$TAG; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART
ours() {
  for d in /proc/[0-9]*; do p=${d#/proc/}
    [ "$p" = "$$" ] && continue; [ "$p" = "$BASHPID" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < $d/environ) || continue
    grep -qx "ROS_DOMAIN_ID=$DOM" <<< "$e" && grep -qx "GZ_PARTITION=$PART" <<< "$e" && echo $p
  done; }
cleanup() {
  L=$(ours); [ -z "$L" ] && return
  echo "cleanup (INT):" $L; kill -INT $L 2>/dev/null; sleep 8
  L=$(ours); [ -n "$L" ] && { echo "cleanup (KILL):" $L; kill -9 $L 2>/dev/null; sleep 1; }
}
# (no start-up sweep: our own shell already carries the domain/partition; TAG must be unique per run)
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-7500} || exit 1
SECONDS=0; echo "$(date +%T) start $TAG (mem $(free -m | awk '/^Mem:/{print $7}') MB)"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART TAG
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
trap 'cleanup; exit 130' INT TERM
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+500)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  sensors:=${SENSORS:-true} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+400)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC after ${SECONDS}s"
WORLD=$WN WORLD_SDF=$SDF timeout ${TEST_TIMEOUT:-5400} python3 "$@"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
exit $rc
