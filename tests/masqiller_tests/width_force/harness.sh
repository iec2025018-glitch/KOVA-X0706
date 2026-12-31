#!/bin/bash
# harness_yos.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Like harness_w.sh, but cleanup never uses pgrep -f: it kills the setsid process groups it started and then
# any leftover process whose /proc/<pid>/environ has this run's ROS_DOMAIN_ID and GZ_PARTITION.
# Exports WPID (world process group) for the test so it can read the server's memory.
S=$HOME/swerve_metrics/masqiller_tests/logs; mkdir -p $S
[ -f $HOME/swerve_metrics/masqiller_tests/yospen/skip_$TAG ] && { echo "SKIPPED $TAG (postponed)"; exit 3; }
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=${DOM:-96}; PART=${PART:-yospen}; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART; TAG=${TAG:-$WN}
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=${EXTRA_RES:+$EXTRA_RES:}$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
cleanup() {
  kill -INT -$R 2>/dev/null; sleep 3; kill -INT -$W -$C 2>/dev/null; sleep 5; kill -9 -$R -$W -$C 2>/dev/null
  for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$$" ] && continue
    grep -qz "^ROS_DOMAIN_ID=$DOM\$" $d/environ 2>/dev/null && grep -qz "^GZ_PARTITION=$PART\$" $d/environ 2>/dev/null && kill -9 $p 2>/dev/null
  done
}
T0=$SECONDS
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+600)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after $((SECONDS-T0))s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW sensors:=${SENSORS:-false} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!
NC=${NC_EXPECT:-6}; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WPID=$W WORLD=$WN python3 "$@"; rc=$?
cleanup
exit $rc
