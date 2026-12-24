#!/bin/bash
# camfix_harness.sh <tag> <world.sdf> <x> <y> <z> <yaw> <WP>
# One headless world + masqiller (lean sensors: d435i 10 Hz + imu) in ROS_DOMAIN_ID 47 / GZ_PARTITION camfix, after
# sim_gate.sh, then camfix_rec.py drives WP and records frames. Env: EXTRA_NODES="cmd1|cmd2" (started after spawn,
# e.g. the terrain node / VO node for a live check, LIVE=1 logs their topics), SPEED, NICE (default 5).
# Cleanup only by PID: processes whose /proc/<pid>/environ has exactly ROS_DOMAIN_ID=47 AND GZ_PARTITION=camfix.
C=$HOME/swerve_metrics/masqiller_tests/vision/camfix; S=$C/logs; mkdir -p $S $C/data
TAG=$1; SDF=$2; X=$3; Y=$4; Z=$5; YAW=$6; export WP=$7
PART=camfix
ours() {
  for p in $(ls /proc | grep -E '^[0-9]+$'); do
    [ "$p" = "$$" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ) 2>/dev/null || continue
    grep -qx "ROS_DOMAIN_ID=47" <<< "$e" && grep -qx "GZ_PARTITION=$PART" <<< "$e" && echo $p
  done; }
cleanup() {
  Lp=$(ours); [ -z "$Lp" ] && return
  echo "cleanup (INT):" $Lp; kill -INT $Lp 2>/dev/null; sleep 8
  Lp=$(ours); [ -n "$Lp" ] && { echo "cleanup (KILL):" $Lp; kill -9 $Lp 2>/dev/null; sleep 1; }
}
trap 'cleanup; exit 130' INT TERM
[ -n "$(ours)" ] && { echo "leftover processes in domain 47/$PART:"; cleanup; }
~/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-5000} || exit 1
renice -n ${NICE:-5} $$ > /dev/null
SECONDS=0; echo "$(date +%T) start $TAG"
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=47 GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TAG ROS2CLI_NO_DAEMON=1
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
WN=$(grep -o '<world name="[^"]*' $SDF | head -1 | cut -d'"' -f2)
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+600)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world $WN up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW \
  sensors:=true cascade:=stages odom_tf:=false leveler:=false \
  drop_sensors:=camera_rear,lidar,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
end=$((SECONDS+400)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge 5 ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log) after ${SECONDS}s"
i=0; IFS='|' read -ra XN <<< "${EXTRA_NODES:-}"
for c in "${XN[@]}"; do i=$((i+1)); setsid bash -c "$c" > $S/extra${i}_$TAG.log 2>&1 & done
WORLD=$WN timeout ${TEST_TIMEOUT:-1200} python3 $C/camfix_rec.py; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc (${SECONDS}s)"
exit $rc
