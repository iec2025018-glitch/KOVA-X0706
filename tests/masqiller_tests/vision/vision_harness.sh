#!/bin/bash
# vision_harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <cmd...>
# Headless world + masqiller for the vision work (pattern: ../harness_w.sh), ROS_DOMAIN_ID 89, GZ_PARTITION vision*.
# Cleanup kills only the process groups started here, then any leftover PID whose /proc/<pid>/environ carries
# BOTH our ROS_DOMAIN_ID and our GZ_PARTITION (never pkill -f / pgrep -f).
# Env: LAUNCH_EXTRA, PART (default vision), TAG, MINMEM (MB for sim_gate.sh, default 7500)
S=$HOME/swerve_metrics/masqiller_tests/vision/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=89; PART=${PART:-vision}; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART; TAG=${TAG:-$WN}
MINMEM=${MINMEM:-7500}
# shared machine-wide launch gate; run from a snapshot so an edit of sim_gate.sh while we block in it cannot break it
cp ~/swerve_metrics/masqiller_tests/sim_gate.sh $S/.sim_gate_snapshot.sh && bash $S/.sim_gate_snapshot.sh $MINMEM || exit 1
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
PIDS=()
cleanup() {
  [ -n "$R" ] && kill -INT -$R 2>/dev/null; sleep 3
  for g in "${PIDS[@]}"; do kill -INT -$g 2>/dev/null; done; sleep 4
  for g in "${PIDS[@]}"; do kill -9 -$g 2>/dev/null; done
  # leftovers (e.g. nodes that called setsid themselves): explicit PIDs with our domain AND partition only
  for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$$" ] && continue
    e=$( { tr '\0' '\n' < $d/environ; } 2>/dev/null) || continue
    echo "$e" | grep -qx "ROS_DOMAIN_ID=$DOM" && echo "$e" | grep -qx "GZ_PARTITION=$PART" && { echo "leftover $p: $(tr '\0' ' ' < $d/cmdline | cut -c1-80)"; kill -9 $p 2>/dev/null; }
  done
}
trap cleanup EXIT
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!; PIDS+=($W)
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!; PIDS+=($C)
end=$((SECONDS+500)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!; PIDS+=($R)
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC after ${SECONDS}s"
WORLD=$WN "$@"; rc=$?
exit $rc
