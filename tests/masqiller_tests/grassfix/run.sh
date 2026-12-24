#!/bin/bash
# run.sh <tag> <motor variant> <record|bt> [driver args...]   env: MAPPER_YAML, POLICY_YAML (extra param files)
# One headless grassfix sim (ROS_DOMAIN_ID 41, GZ_PARTITION grassfix), niced; stops itself (stop.sh) at the end.
T=$HOME/swerve_metrics/masqiller_tests/grassfix; TAG=$1; MV=$2; MODE=$3; shift 3
if [ "$MV" = default ]; then MV=$(sed -n "s/^  variant: *\([A-Za-z0-9_]*\).*/\1/p" $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | head -1); fi   # motor_model.yaml default, resolved at start
L=$T/logs/$TAG; rm -rf $L; mkdir -p $L
if [ -n "${REMOTE_SLOT:-}" ]; then   # laptop 2 (run_remote.sh): keep the slot's ROS_DOMAIN_ID / GZ_PARTITION
  export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
else
  export ROS_DOMAIN_ID=41 GZ_PARTITION=grassfix GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
fi
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION" > $L/env   # stop.sh kills only processes with these
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 5000 || exit 1
source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
export MOTOR=$MV GRASSFIX_MAPPER_YAML=${MAPPER_YAML:-} GRASSFIX_POLICY_YAML=${POLICY_YAML:-}
MEMCAP=""; systemd-run --user --scope -q -p MemoryMax=4500M true 2>/dev/null && MEMCAP="systemd-run --user --scope -q -p MemoryMax=4500M"   # 23:10 rule
bg() { n=$1; shift; setsid nice -n 10 "$@" > $L/$n.log 2>&1 < /dev/null & echo $! >> $L/pids; }
say() { echo "$(date +%T) $*" | tee -a $L/run.log; }
SDF=${WORLD:-grassfix}; case $SDF in */*) ;; *) SDF=$T/$SDF.sdf;; esac
WN=$(grep -o '<world name="[^"]*' $SDF | head -1 | cut -d'"' -f2); export GF_WORLD=$WN
say "world $SDF ($WN) pose ${POSE:-default} tag $TAG motor $MV mode $MODE args $* mapper ${MAPPER_YAML:-default} policy ${POLICY_YAML:-default}"
EGLV=/usr/share/glvnd/egl_vendor.d/10_nvidia.json; [ -f $EGLV ] || EGLV=${__EGL_VENDOR_LIBRARY_FILENAMES:-}
__EGL_VENDOR_LIBRARY_FILENAMES=$EGLV bg world $MEMCAP gz sim -r -s --headless-rendering $SDF
bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
for i in $(seq 100); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" && break; sleep 3; done
say "world up"
DROP=${DROP:-camera_rear,imu_a,imu_b,imu_c,tof_f,tof_bl_cliff,tof_br_cliff}
bg spawn ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN ${POSE:-x:=0.0 y:=0.0 z:=0.12 yaw:=0.0} ${SPAWN_EXTRA:-} \
  sensors:=true cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=$MV \
  leveler:=false drop_sensors:=$DROP sensor_rates:=d435i:10,tof:10
sleep 25
bg stack ros2 launch $T/stack.launch.py
sleep 10
say "driver start"
nice -n 10 python3 $T/drive.py $L $MODE "$@" > $L/drive.log 2>&1
say "driver done: $(cat $L/summary.json 2>/dev/null | tr -d '\n ')"
$T/stop.sh $L
say "stopped"
