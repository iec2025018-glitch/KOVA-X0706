#!/bin/bash
# probe.sh <tag> <world.sdf> <world_name> <x> <y> <z> <yaw>   (11 Dec, Yosemite Nav2 gate investigation)
# ONE headless Yosemite sim + masqiller in ROS_DOMAIN_ID 98 / GZ_PARTITION yos98 (never the planning queue's 88/plan1),
# through the shared sim_gate.sh (NEED 7500), then probe.py (RTF + CPU per sim-second, perception, optional Nav2 goal).
# Cleanup only by PID: processes whose /proc/<pid>/environ has exactly ROS_DOMAIN_ID=98 AND GZ_PARTITION=yos98.
# Env: SENSORS (true), LAUNCH_EXTRA, NAV (1), GOAL, REST_WALL, DRIVE_WALL, CMD_VX (no-nav drive)
D=$HOME/swerve_metrics/masqiller_tests/planning/yosgate_probe; S=$D/logs; mkdir -p $S
TAG=$1; SDF=$2; WN=$3; X=$4; Y=$5; Z=$6; YAW=$7
export ROS_DOMAIN_ID=98 GZ_PARTITION=yos98 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TAG
ours() {
  for p in $(ls /proc | grep -E '^[0-9]+$'); do
    [ "$p" = "$$" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ) 2>/dev/null || continue
    grep -qx "ROS_DOMAIN_ID=98" <<< "$e" && grep -qx "GZ_PARTITION=yos98" <<< "$e" && echo $p
  done; }
cleanup() {
  L=$(ours); [ -z "$L" ] && return
  echo "cleanup (INT):" $L; kill -INT $L 2>/dev/null; sleep 8
  L=$(ours); [ -n "$L" ] && { echo "cleanup (KILL):" $L; kill -9 $L 2>/dev/null; sleep 1; }
}
[ -n "$(ours)" ] && { echo "leftover processes in 98/yos98:"; cleanup; }
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
echo "$(date +%T) start $TAG (mem $(free -m | awk '/^Mem:/{print $7}') MB, load $(cut -d' ' -f1 /proc/loadavg), gz sims $(ps -eo comm= | grep -c '^gz-sim-main$'))"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
SECONDS=0
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  sensors:=${SENSORS:-true} ${LAUNCH_EXTRA:-cascade:=stages odom_tf:=false stability_guard:=true} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WPID=$W WORLD=$WN timeout ${PROBE_TIMEOUT:-2400} python3 $D/probe.py; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
