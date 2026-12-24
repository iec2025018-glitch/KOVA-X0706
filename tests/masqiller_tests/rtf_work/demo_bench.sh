#!/bin/bash
# demo_bench.sh <tag> <reconf|yosemite_reconf> : headless mirror of planning/demo/start_demo.sh (reconf branches) for
# RTF / CPU measurement. ROS_DOMAIN_ID 45, GZ_PARTITION rtfwork; cleanup only of processes with that environment.
# Env (all optional; defaults = the demo as start_demo.sh runs it):
#   SDF=<world>          another world file (e.g. a 2 ms copy)        SPAWN_EXTRA="arg:=v ..." extra spawn args
#   STACK=<launch.py>|none  another stack launch (default: the demo's); none = robot only, idle   WINDOWS=1 panel+explain (Qt offscreen) | 0 none
#   CLOCK=bridge|<hz>    /clock via ros_gz_bridge (default) or masqiller_sim_perf clock_throttle at <hz> sim
#   FAST=0|1             1: Python nodes on the EventsExecutor (masqiller_sim_perf fastpy)
#   MERGED=0|1           1: the light per-robot Python nodes in one process (rtf_work/merged)
#   GUI=0|1 GUICFG=<file>  1: Gazebo window on the desktop (as start_demo.sh)
#   WARM=40 WIN=90       wall seconds before / of the measurement      GATE=1 (sim_gate) | 0
#   RUN_AFTER=<cmd>      instead of bench.py (e.g. a behaviour test)  PYSPY="<node> ..." py-spy record those
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; D=$HOME/swerve_metrics/masqiller_tests/planning/demo
TAG=$1; WORLD=${2:-reconf}; L=$W/logs/$TAG; mkdir -p $L; rm -f $L/*.log
export ROS_DOMAIN_ID=45 GZ_PARTITION=rtfwork GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DEMO_WORLD=$WORLD
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=45 <<< "$e" && grep -qx GZ_PARTITION=rtfwork <<< "$e" && echo $p; done; }
cleanup() { local K; K=$(ours); [ -n "$K" ] && kill -INT $K 2>/dev/null
  for i in $(seq 10); do sleep 1; [ -z "$(ours)" ] && break; done; K=$(ours); [ -n "$K" ] && kill -9 $K 2>/dev/null; }
cleanup
if [ "${GATE:-1}" = 1 ]; then
  [ $WORLD = yosemite_reconf ] && export SIM_GATE_HEAVY=1
  $HOME/swerve_metrics/masqiller_tests/sim_gate.sh 7500 2 || exit 1
fi
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
if [ "${FAST:-0}" = 1 ]; then export MASQ_FAST_EXECUTOR=1 PYTHONPATH=$HOME/ros2_ws/install/masqiller_sim_perf/share/masqiller_sim_perf/fastpy:$PYTHONPATH; fi
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
XA="leveler:=false drop_sensors:=${DROP:-camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof} sensor_rates:=${RATES:-d435i:10} max_wheel_speed:=19.0"   # DROP, RATES: default = start_demo.sh since 23:40 (L2 kept)
case $WORLD in
  reconf) SDF=${SDF:-$D/reconf_demo.sdf}; POSE="x:=0.0 y:=0.0 z:=0.37 yaw:=0.0";;
  yosemite_reconf) SDF=${SDF:-$D/yosemite_reconf.sdf}; POSE="x:=35.0 y:=-29.0 z:=4.92 yaw:=4.2324";;
  custom) SDF=${SDF:?SDF needed}; POSE=${POSE:?POSE needed};;        # physics checks: any world, POSE="x:=.. y:=.. z:=.. yaw:=.."
  *) echo "world?"; exit 2;;
esac
WN=$(grep -o '<world name="[^"]*' $SDF | head -1 | cut -d'"' -f2)
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
bg() { n=$1; shift; setsid "$@" > $L/$n.log 2>&1 < /dev/null & }
say() { echo "$(date +%T) $*"; }
MV=${MOTOR:-jgb37_520_12v_330rpm}; ML="motor_model:=true motor_variant:=$MV"
say "[$TAG] world $WN ($SDF), load $(cut -d' ' -f1 /proc/loadavg)"
{ echo "motor_variant $MV"; md5sum $SH/config/masqiller_models/motor_model.yaml \
    $HOME/ros2_ws/src/masqiller_description/urdf/masqiller.urdf.xacro $HOME/ros2_ws/src/masqiller_description/urdf/masqiller_gazebo.xacro \
    $HOME/ros2_ws/src/swerve_sim_env/launch/spawn_masqiller.launch.py
  echo "robot_scripts $(cat $HOME/ros2_ws/src/masqiller_description/scripts/*.py $HOME/ros2_ws/src/swerve_sim_env/scripts/roboterrain/*.py | md5sum | cut -c1-12)"
  echo "MASQILLER_DRIVE_MOTOR=${MASQILLER_DRIVE_MOTOR:-unset} FROZEN=${FROZEN:-none} CLOCK=${CLOCK:-bridge} FAST=${FAST:-0} SDF=$(basename $SDF) XA=$XA"; } > $L/provenance.txt 2>&1
T0=$SECONDS
__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json bg world systemd-run --user --scope --quiet -p MemoryMax=${GZ_MEM:-$([ $WORLD = yosemite_reconf ] && echo 6G || echo 3G)} -p MemorySwapMax=2G gz sim -r -s --headless-rendering $SDF
if [ "${CLOCK:-bridge}" = bridge ]; then bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock
else bg clock ros2 run masqiller_sim_perf clock_throttle --ros-args -p rate:=${CLOCK}; fi
for i in $(seq 200); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" && break; sleep 3; done
say "world up after $((SECONDS-T0)) s"
bg spawn ros2 launch ${SPAWN_LAUNCH:-swerve_sim_env spawn_masqiller.launch.py} world_name:=$WN $POSE \
  sensors:=true cascade:=stages odom_tf:=false stability_guard:=true $ML $XA ${SPAWN_EXTRA:-}
for i in $(seq 150); do [ $(grep -c "Configured and activated" $L/spawn.log) -ge 6 ] && break; sleep 2; done
say "robot up: $(grep -c 'Configured and activated' $L/spawn.log)/6 controllers"
timeout 20 gz topic -l 2>/dev/null | grep -E "camera|depth|lidar|scan|imu|tof|l2|points" | sort > $L/gz_sensor_topics.txt
if [ "${STACK:-}" != none ]; then
  bg stack ros2 launch ${STACK:-$D/reconf_demo.launch.py}
  bg laps python3 $W/demo/demo_reconf.py --ros-args -p use_sim_time:=true
fi
if [ "${WINDOWS:-1}" = 1 ] && [ "${STACK:-}" != none ]; then
  QT_QPA_PLATFORM=offscreen bg panel python3 $W/demo/demo_panel.py --ros-args -p use_sim_time:=true
  REC_FPS=10 EXPLAIN_KIND=feature QT_QPA_PLATFORM=offscreen bg explain python3 $W/demo/explain_window.py --ros-args -p use_sim_time:=true
fi
if [ "${GUI:-0}" = 1 ]; then    # the real Gazebo window on the desktop, as start_demo.sh (GUICFG: gui config file)
  QT_QPA_PLATFORM=xcb bg gui systemd-run --user --scope --quiet -p MemoryMax=5500M -p MemorySwapMax=3G gz sim -g --gui-config ${GUICFG:-$D/gui_clean.config}
  sleep 15; gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, follow_target: {name: \"masqiller\"}, follow_offset: {x: -1.5, y: -0.55, z: 0.75}, follow_pgain: 0.05, track_pgain: 0.05"
fi
say "stack started"
if [ -n "$RUN_AFTER" ]; then WN=$WN L=$L bash -c "$RUN_AFTER"; rc=$?
else WORLD_NAME=$WN WARM=${WARM:-40} WIN=${WIN:-90} TAG=$TAG python3 $W/bench.py > $W/results/$TAG.txt 2>&1; rc=$?
  tail -3 $W/results/$TAG.txt | cut -c1-400; fi
cp -p $W/demo/logs/reconf_trace.csv $L/ 2>/dev/null
cleanup; say "[$TAG] done rc $rc"
exit $rc
