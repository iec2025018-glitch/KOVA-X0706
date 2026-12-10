#!/bin/bash
# run_mount.sh <tag> : one headless masqiller_test world with the mount-study options, domain 98, after the shared sim gate.
# Default xacro (sensor_mount v2 and its auto choices): MASQILLER_* overrides are cleared unless KEEP_ENV=1.
# Kills only by PID / process group of what it started, plus an environ-checked sweep (ROS_DOMAIN_ID=98 + GZ_PARTITION; sim_gate's lock-holding sleep is left alone).
TAG=${1:-mount}; H=$(cd "$(dirname "$0")" && pwd); L=$H/logs; mkdir -p $L
export ROS_DOMAIN_ID=98 GZ_PARTITION=mount_$TAG
[ "${KEEP_ENV:-0}" = 1 ] || unset MASQILLER_LIDAR MASQILLER_IMU_CONFIG MASQILLER_SENSOR_MOUNT MASQILLER_CAMERA_REAR MASQILLER_ELECTRONICS
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1      # shared machine-wide launch gate (lock, memory, sim count)
MEM=$(free -m | awk '/^Mem:/{print $7}')
echo "$(date +%T) start $TAG (mem $MEM MB) env: $(env | grep ^MASQILLER_ | tr '\n' ' ')"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
SDF=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf; WN=masqiller_test
setsid gz sim -r -s --headless-rendering $SDF > $L/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $L/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+300)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || break; done
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=0 y:=0 z:=0.12 yaw:=0 \
  cascade:=stages > $L/spawn_$TAG.log 2>&1 & R=$!
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $L/spawn_$TAG.log) -ge 6 ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $L/spawn_$TAG.log)"
timeout 300 python3 $H/mount_check.py; rc=$?
kill -INT -$R 2>/dev/null; sleep 4; kill -INT -$W -$C 2>/dev/null; sleep 5; kill -9 -$R -$W -$C 2>/dev/null
P=""; for p in $(ls /proc | grep -E '^[0-9]+$'); do grep -qzx "ROS_DOMAIN_ID=98" /proc/$p/environ 2>/dev/null && grep -qzx "GZ_PARTITION=mount_$TAG" /proc/$p/environ 2>/dev/null && [ $p != $$ ] && [ "$(cat /proc/$p/comm 2>/dev/null)" != sleep ] && P="$P $p"; done
[ -n "$P" ] && { echo "cleanup:$P"; for p in $P; do kill -9 $p 2>/dev/null; done; }
echo "$(date +%T) done $TAG rc=$rc"; exit $rc
