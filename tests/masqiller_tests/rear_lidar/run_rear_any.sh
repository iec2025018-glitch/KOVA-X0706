#!/bin/bash
# run_rear_any.sh MODE MOUNT TAG  (= run_rear.sh, but keeps the caller's ROS_DOMAIN_ID / GZ_PARTITION: run_remote.sh)
# run_rear.sh MODE MOUNT TAG   (MODE before|after, MOUNT default|upright|inverted|none): one headless sim, domain 42 / rearlidar
# default = the URDF defaults (inverted L2 since 24 Dec), no overrides; MOTOR=<variant> pins the drive motor (empty: spawn default)
D=$HOME/swerve_metrics/masqiller_tests/rear_lidar; L=$D/logs; mkdir -p $L; cd $D
MODE=${1:-after}; MOUNT=${2:-upright}; TAG=${3:-${MODE}_${MOUNT}}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} GZ_PARTITION=${GZ_PARTITION:-rearlidar} GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST REAR_MODE=$MODE REAR_TAG=$TAG
case $MOUNT in none) export MASQILLER_LIDAR=2d;; upright) export MASQILLER_LIDAR=l2 MASQILLER_LIDAR_MOUNT=upright;; inverted) export MASQILLER_LIDAR=l2;; esac
MOTOR_ARGS=${MOTOR:+motor_variant:=$MOTOR max_wheel_speed:=19.0}
[ "$MOUNT" = inverted ] && export MASQILLER_CALIBRATION=$D/lidar_inverted.yaml
[ -n "$REMOTE_SLOT" ] || $HOME/swerve_metrics/masqiller_tests/sim_gate.sh 5000 || exit 1
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
bg() { n=$1; shift; setsid nice -n 10 "$@" > $L/${TAG}_$n.log 2>&1 < /dev/null & echo $! >> $L/${TAG}.pids; }
say() { echo "$(date +%T) $*"; }
: > $L/${TAG}.pids
say "mode $MODE mount $MOUNT tag $TAG motor ${MOTOR:-spawn default}"
EGLV=/usr/share/glvnd/egl_vendor.d/10_nvidia.json; [ -f $EGLV ] || { EGLV=; unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME; }
__EGL_VENDOR_LIBRARY_FILENAMES=$EGLV bg world gz sim -r -s --headless-rendering $D/rear_test.sdf
bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
for i in $(seq 100); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/rear_test/create$" && break; sleep 3; done
say "world up"
bg spawn ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=rear_test x:=0.0 y:=0.0 z:=0.12 yaw:=0.0 \
  sensors:=true cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true $MOTOR_ARGS \
  leveler:=false drop_sensors:=camera_rear,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0
for i in $(seq 120); do [ $(grep -c "Configured and activated" $L/${TAG}_spawn.log) -ge 6 ] && break; sleep 2; done
say "robot up: $(grep -c 'Configured and activated' $L/${TAG}_spawn.log)/6 controllers"
bg stack ros2 launch $D/rear_stack.launch.py
sleep 5
setsid nice -n 10 timeout 900 python3 $D/rear_test.py --ros-args -p use_sim_time:=true > $L/${TAG}_test.log 2>&1 < /dev/null
say "test exit $?"
# stop only our processes: environ has ROS_DOMAIN_ID=42 AND GZ_PARTITION=rearlidar (not this script's ancestors)
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=$ROS_DOMAIN_ID <<< "$e" && grep -qx GZ_PARTITION=$GZ_PARTITION <<< "$e" && echo $p; done; }
K=$(ours); [ -n "$K" ] && kill -INT $K 2>/dev/null; for i in $(seq 10); do sleep 1; [ -z "$(ours)" ] && break; done
K=$(ours); [ -n "$K" ] && kill -9 $K 2>/dev/null
say "stopped"; cat $L/${TAG}_summary.json 2>/dev/null | head -60
