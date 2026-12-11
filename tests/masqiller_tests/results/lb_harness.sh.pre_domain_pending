#!/bin/bash
# lb_harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Headless world + masqiller for the load-balancing study. ROS_DOMAIN_ID=108, GZ_PARTITION=lean_<TAG>.
# Launch goes through the shared memory gate. Cleanup kills only processes whose /proc/<pid>/environ carries BOTH
# our domain and our partition, by explicit PID (no pkill -f / pgrep -f).
# Env: TAG (required), LAUNCH_EXTRA, SENSORS_DROP (default tof,d435i,lidar,camera_rear: the IMUs stay)
set -u
TAG=${TAG:?TAG}; S=$HOME/swerve_metrics/research/load_balancing/sim/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
set +u; source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash; set -u   # ROS setup scripts read unset vars (AMENT_TRACE_SETUP_FILES)
# LB_DOMAIN (11 Dec harness3): default 108 as before; 108 puts the Fast DDS ports (34400+) inside the Linux ephemeral
# range (ROS docs: 0-101 on Linux). chain4 uses an unused safe domain.
DOMID=${LB_DOMAIN:-108}
export ROS_DOMAIN_ID=$DOMID GZ_PARTITION=lean_$TAG MASQILLER_ELECTRONICS=true
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json

killmine() {   # $1 = signal
  for d in /proc/[0-9]*; do
    p=${d#/proc/}; [ "$p" = "$$" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < $d/environ) || continue
    echo "$e" | grep -qx "ROS_DOMAIN_ID=$DOMID" && echo "$e" | grep -qx "GZ_PARTITION=lean_$TAG" && kill -$1 $p 2>/dev/null
  done
}
trap 'killmine INT; sleep 3; killmine KILL' EXIT

setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 &
W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400))
until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; exit 1; }
done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  drop_sensors:=${SENSORS_DROP:-tof,d435i,lidar,camera_rear} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
NC=6
end=$((SECONDS+300))
until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN timeout ${TEST_TIMEOUT:-5400} python3 "$@"
rc=$?
exit $rc
