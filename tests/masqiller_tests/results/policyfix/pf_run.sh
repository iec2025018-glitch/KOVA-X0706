#!/bin/bash
# pf_run.sh WORLD TAG CODE_DIR CFG [MOTOR] : one headless leg (out) of the reconf demo course with a snapshot of the
# masqiller_reconfig code, for the policyfix A/B. WORLD = reconf | yosemite_reconf. Output: runs/TAG/
MY=$HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml
YV=$(grep -m1 -E '^\s+variant:' $MY | awk '{print $2}')     # the motor_model.yaml default, read right before the run
W=$1; TAG=$2; CODE=$3; CFG=$4; MV=${5:-$YV}
PF=$HOME/swerve_metrics/masqiller_tests/results/policyfix; D=$HOME/swerve_metrics/masqiller_tests/planning/demo
O=$PF/runs/$TAG; rm -rf $O; mkdir -p $O; cd $O
if [ -n "${REMOTE_SLOT:-}" ]; then DOM=$ROS_DOMAIN_ID; PART=$GZ_PARTITION; else DOM=44; PART=policyfix; fi   # laptop 2: run_remote slot
export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
say() { echo "$(date +%T) $*" | tee -a $O/run.log; }
[ -n "${REMOTE_SLOT:-}" ] || SIM_GATE_HOLD=120 $HOME/swerve_metrics/masqiller_tests/sim_gate.sh $([ $W != yosemite_reconf ] && echo 3000 || echo 6500) 3 2>>$O/run.log || exit 1
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
case $W in
  reconf) SDF=$D/reconf_demo.sdf; POSE="x:=0.0 y:=0.0 z:=0.37 yaw:=0.0"; DW=reconf;;
  flaws) SDF=$D/flaws_demo.sdf; POSE="x:=0.0 y:=0.0 z:=0.12 yaw:=0.0"; DW=flaws; export PF_PLAIN=1;;
  yosemite_reconf) SDF=$D/yosemite_reconf.sdf; POSE="x:=35.0 y:=-29.0 z:=4.92 yaw:=4.2324"; DW=yosemite_reconf;;
  *) echo world?; exit 2;;
esac
XA="leveler:=false drop_sensors:=camera_rear,lidar,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0"
WN=$(grep -o '<world name="[^"]*' $SDF | head -1 | cut -d'"' -f2)
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
PIDS=""
bg() { n=$1; shift; setsid "$@" > $O/$n.log 2>&1 < /dev/null & PIDS="$PIDS $!"; echo $PIDS > $O/pids; }
cleanup() {
  for p in $PIDS; do e=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null) || continue
    grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && kill -INT -- -$p 2>/dev/null; done
  sleep 6
  for p in $PIDS; do e=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null) || continue
    grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && kill -9 -- -$p 2>/dev/null; done
  # leftovers in our sessions (children that outlived their leader)
  for p in $(ps -u $USER -o pid=); do e=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null) || continue
    grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && grep -qx PF_TAG=$TAG <<< "$e" && kill -9 $p 2>/dev/null; done
  say "stopped"
}
export PF_TAG=$TAG
trap cleanup EXIT
SCOPE="systemd-run --user --scope -p MemoryMax=4500M -q"; [ -n "${REMOTE_SLOT:-}" ] && SCOPE=""
say "world $WN, motor $MV (motor_model.yaml variant: $YV), code $CODE, cfg $CFG"
if [ -n "${REMOTE_SLOT:-}" ]; then unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME; bg world gz sim -r -s --headless-rendering $SDF
else __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json bg world $SCOPE gz sim -r -s --headless-rendering $SDF; fi
bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
for i in $(seq 200); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" && break; sleep 3; done
say "world up"
bg spawn ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN $POSE sensors:=true cascade:=stages \
  odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=$MV $XA
for i in $(seq 150); do [ $(grep -c "Configured and activated" $O/spawn.log) -ge 6 ] && break; sleep 2; done
say "robot up: $(grep -c 'Configured and activated' $O/spawn.log)/6 controllers"
ST="-p use_sim_time:=true"
NAVS=$(ros2 pkg prefix masqiller_navigation)/share/masqiller_navigation/config/sensors.yaml
RECS=$(ros2 pkg prefix masqiller_recovery)/share/masqiller_recovery/config/terrain_proprioception.yaml
MAPPER="python3 $PF/mapper_snapshot.py"; [ "${PF_MAPPER:-}" = live ] && MAPPER="ros2 run masqiller_navigation elevation_mapper.py"
say "mapper: $MAPPER"
bg mapper $MAPPER --ros-args -r __node:=elevation_mapper --params-file $NAVS $ST -p odom_topic:=/odom_gt
bg proprio ros2 run masqiller_recovery terrain_proprioception.py --ros-args -r __node:=terrain_proprioception --params-file $RECS $ST -r /odometry/filtered:=/odom
bg policy python3 $CODE/reconfig_policy.py --ros-args -r __node:=reconfig_policy --params-file $CFG $ST -p mode:=anticipatory \
  -p height_topic:=/reconfig/ride_height -p motor_variant:=$MV
bg leveler ros2 run masqiller_description corner_leveler.py --ros-args -r __node:=corner_leveler $ST -p level_body:=true \
  -p width_command:=false -r /lift_controller/commands:=/corner_leveler/lift_commands -r /ride_height:=/reconfig/ride_height
bg arbiter python3 $CODE/lift_arbiter.py --ros-args -r __node:=lift_arbiter --params-file $CFG $ST -p base_topic:=/reconfig/ride_height
bg bt python3 $CODE/mission_bt.py --ros-args -r __node:=mission_bt --params-file $CFG $ST -p backend:=follow
export PF_REC=$O/rec DEMO_WORLD=$DW PF_TRACE=$O/trace.csv
bg rec python3 $PF/pf_rec.py --ros-args $ST
bg laps python3 $PF/${PF_LAPS:-pf_laps.py} --ros-args $ST
say "all started"
T0=$(date +%s); LIM=${PF_WALL_S:-2700}
while [ ! -f $O/trace.csv.done ] && [ $(( $(date +%s) - T0 )) -lt $LIM ]; do sleep 10; done
[ -f $O/trace.csv.done ] && say "leg done (sim t $(cat $O/trace.csv.done))" || say "TIMEOUT after $LIM s"
sleep 3
