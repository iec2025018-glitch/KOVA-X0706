#!/bin/bash
# harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Like ../harness_w.sh, but: goes through the shared sim_gate, fixed ROS_DOMAIN_ID 101 and GZ_PARTITION stab_<TAG>,
# and cleans up ONLY by explicit PIDs whose /proc/<pid>/environ carries both this domain and this partition
# (no pkill -f / pgrep -f). Env: TAG (required), SENSORS, LAUNCH_EXTRA, ROBOT_ENV ("VAR=val ..." for the spawn,
# e.g. MASQILLER_ELECTRONICS=true), SIDECAR (a python script run in the background next to the test).
TAG=${TAG:?TAG}; S=$HOME/swerve_metrics/masqiller_tests/stab101/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=101 GZ_PARTITION=stab_$TAG
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
cleanup() {
  for g in $R $SC $C $W; do kill -INT -$g 2>/dev/null; done; sleep 4
  for g in $R $SC $C $W; do kill -9 -$g 2>/dev/null; done
  for d in /proc/[0-9]*; do p=${d#/proc/}
    [ "$p" = "$$" ] && continue
    if grep -qz "^ROS_DOMAIN_ID=101$" $d/environ 2>/dev/null && grep -qz "^GZ_PARTITION=stab_$TAG$" $d/environ 2>/dev/null; then
      kill -9 $p 2>/dev/null && echo "cleanup: killed $p $(tr '\0' ' ' < $d/cmdline 2>/dev/null | cut -c1-80)"
    fi
  done
}
trap cleanup EXIT
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid env ${ROBOT_ENV:-} ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW sensors:=${SENSORS:-true} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
SC=; [ -n "${SIDECAR:-}" ] && { setsid python3 $SIDECAR > $S/sidecar_$TAG.log 2>&1 & SC=$!; }
WORLD=$WN timeout ${HARNESS_TIMEOUT:-2400} python3 "$@"; rc=$?   # time limit counts from here, not from the sim_gate wait
exit $rc
