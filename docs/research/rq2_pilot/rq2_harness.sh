#!/bin/bash
# rq2_harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Copy of masqiller_tests/harness_w.sh for the RQ2 pilot with a stricter cleanup: no pgrep -f; processes are
# found by scanning /proc/<pid>/cmdline and killed only if their environ has exactly our ROS_DOMAIN_ID AND GZ_PARTITION.
# Env: DOM (default 97), PART (default rq2), SENSORS, LAUNCH_EXTRA, TAG, MINMEM (MB available before start, 7500)
S=$HOME/swerve_metrics/research/rq2_pilot/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=${DOM:-97}; PART=${PART:-rq2}; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART; TAG=${TAG:-$WN}
MINMEM=${MINMEM:-7500}
until [ $(free -m | awk '/^Mem:/{print $7}') -ge $MINMEM ]; do echo "waiting for memory ($(free -m | awk '/^Mem:/{print $7}') MB)"; sleep 30; done
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW sensors:=${SENSORS:-false} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN python3 "$@"; rc=$?
kill -INT -$R 2>/dev/null; sleep 3
ours() {   # PIDs whose environ has exactly our domain and partition and whose cmdline matches $1 (regex)
  for d in /proc/[0-9]*; do p=${d#/proc/}
    tr '\0' '\n' < $d/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOM" || continue
    tr '\0' '\n' < $d/environ 2>/dev/null | grep -qx "GZ_PARTITION=$PART" || continue
    tr '\0' ' ' < $d/cmdline 2>/dev/null | grep -qE "$1" && echo $p
  done; }
for p in $(ours "swerve_odometry.py|swerve_driver.py|mimic_follower.py|lift_actuator.py|motor_model.py|corner_leveler.py|parameter_bridge|robot_state_publisher|spawn_masqiller.launch|controller_manager/spawner"); do kill -9 $p 2>/dev/null; done
kill -INT -$W -$C 2>/dev/null; sleep 5; kill -9 -$R -$W -$C 2>/dev/null
for p in $(ours "gz sim|gz-sim|ruby"); do kill -9 $p 2>/dev/null; done
exit $rc
