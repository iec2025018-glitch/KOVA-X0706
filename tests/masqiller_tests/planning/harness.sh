#!/bin/bash
# harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# One headless world + masqiller in ROS_DOMAIN_ID 88 (env PLAN_DOMAIN) / GZ_PARTITION plan* (env PART), after the shared sim_gate.sh.
# Cleanup only by PID: processes whose /proc/<pid>/environ has exactly ROS_DOMAIN_ID=88 AND GZ_PARTITION=$PART.
# Env: PART (plan*), TAG, SENSORS, LAUNCH_EXTRA ("arg:=v ..."), MEM_MIN (MB, default 7500)
T=$HOME/swerve_metrics/masqiller_tests/planning; S=$T/logs; mkdir -p $S $T/results
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
PART=${PART:-plan1}; TAG=${TAG:-$WN}; PD=${PLAN_DOMAIN:-88}   # 12 Dec: PLAN_DOMAIN lets parallel campaigns use other free IDs (DOMAINS.md)
case "$PART" in plan*) ;; *) echo "PART must start with plan"; exit 2;; esac
ours() {  # PIDs in our domain + partition (exact env entries), never this shell
  for p in $(ls /proc | grep -E '^[0-9]+$'); do
    [ "$p" = "$$" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ) 2>/dev/null || continue
    grep -qx "ROS_DOMAIN_ID=$PD" <<< "$e" && grep -qx "GZ_PARTITION=$PART" <<< "$e" && echo $p
  done; }
cleanup() {
  L=$(ours); [ -z "$L" ] && return
  echo "cleanup (INT):" $L; kill -INT $L 2>/dev/null; sleep 8
  L=$(ours); [ -n "$L" ] && { echo "cleanup (KILL):" $L; kill -9 $L 2>/dev/null; sleep 1; }
}
[ -n "$(ours)" ] && { echo "leftover processes in domain $PD/$PART:"; cleanup; }
# shared machine-wide launch gate (lock + >= 7500 MB available + < 4 gz-sim-main), as required for all agents
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-7500} || exit 1
MEM=$(free -m | awk '/^Mem:/{print $7}'); SECONDS=0
echo "$(date +%T) start $TAG (mem $MEM)"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$PD GZ_PARTITION=$PART TAG
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  sensors:=${SENSORS:-true} ${LAUNCH_EXTRA:-cascade:=stages odom_tf:=false} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN WORLD_SDF=$SDF timeout ${TEST_TIMEOUT:-3000} python3 "$@"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc"
exit $rc
