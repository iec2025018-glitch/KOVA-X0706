#!/bin/bash
# start_demo.sh [maze|yosemite|reconf|yosemite_reconf]   (reconf: the robot changes width and height with the terrain)
#   Live view: Gazebo window + RViz (lidar, map, costmaps, paths, depth) + vision/sensor window,
# with the robot driving a goal tour through Nav2. Stop everything with ./stop_demo.sh
# Env: TOUR=0 (no automatic goals; use RViz "2D Goal Pose"), PERCEPTION=0 (no terrain classifier), MOTOR=ideal
# PROFILE=lean (opt-in sim speed-up, rtf_work 24 Dec): /clock decimated to 200 Hz sim (masqiller_sim_perf clock_throttle)
#   and every Python node on the C++ EventsExecutor (fastpy); same behaviour, ~2.6x less CPU per sim second.
# GUI=0: no Gazebo window (RViz + panels only; saves the GUI's ~0.6-0.9 core).
# FAULT_DETECTOR=1 (opt-in, default 0 = unchanged): also start masqiller_description fault_detector.py (spawn arg
#   fault_detector:=true): free / locked drive motor and stuck steering -> /fault/failed_wheels, which mission_bt
#   (reconf worlds) turns into the wheel_fault event (stop, freeze width, speed cap). The driver's 3-wheel allocation
#   additionally needs FAULT_MODE=aware (spawn fault_mode:=aware; default off).
D=$HOME/swerve_metrics/masqiller_tests/planning/demo; L=/home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/logs; mkdir -p $L; cd $D
export ROS_DOMAIN_ID=57 GZ_PARTITION=rlbridge_steps_classmap_fixtip GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TAG=demo
export DEMO_WORLD=${1:-maze}; echo $DEMO_WORLD > $L/world
: stop_demo skipped
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-7500} || exit 1
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
LEAN=0; [ "${PROFILE:-}" = lean ] && LEAN=1
[ $LEAN = 1 ] && source $(ros2 pkg prefix masqiller_sim_perf)/share/masqiller_sim_perf/fastpy/fast_env.sh
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
case $DEMO_WORLD in
  maze) SDF=$SH/worlds/roboterrain/rt_maze.sdf; POSE="x:=-2.0 y:=0.0 z:=0.25 yaw:=1.5708"; RV=demo.rviz;;
  yosemite) SDF=$D/yosemite_demo.sdf; POSE="x:=36.2 y:=-29.8 z:=5.09 yaw:=-2.013"; RV=demo_yosemite.rviz;;  # road route
  reconf) SDF=$D/reconf_demo.sdf; POSE="x:=0.0 y:=0.0 z:=0.37 yaw:=0.0"; RV=demo_reconf.rviz
    XA="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0"; GC="--gui-config $D/gui_clean.config";;
  yosemite_reconf) SDF=/home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/yw/yosemite_reconf_steps.sdf; POSE="x:=23.641 y:=-50.820 z:=4.88 yaw:=4.2324"; RV=demo_reconf.rviz
    XA="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0"; GC="--gui-config $D/gui_yosemite.config";;
  flaws) SDF=$D/flaws_demo.sdf; POSE="x:=0.0 y:=0.0 z:=0.12 yaw:=0.0"; RV=demo_reconf.rviz
    XA="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof_f,tof_bl_cliff,tof_br_cliff sensor_rates:=d435i:10,tof:10"; GC="--gui-config $D/gui_clean.config";;   # lean: rear obstacle ToFs kept (blind reversing)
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
MV=${MOTOR:-gm37_555pm_12v_250rpm_enc}   # 24 Dec 2026: the sim uses the 555 motor only (was jgb37_520_12v_330rpm)
if [ "$MV" = ideal ]; then ML=""; NV="motor_variant:=none"; else ML="motor_model:=true motor_variant:=$MV"; NV="motor_variant:=$MV"; fi
FD=""; [ "${FAULT_DETECTOR:-0}" = 1 ] && FD="fault_detector:=true"   # f4 (risk suite): opt-in, default off
[ -n "${FAULT_MODE:-}" ] && FD="$FD fault_mode:=$FAULT_MODE"
say "world $WN, motor $MV, profile ${PROFILE:-default}${FD:+, $FD}"
__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json bg world gz sim -r -s --headless-rendering $SDF
if [ $LEAN = 1 ]; then bg clock ros2 run masqiller_sim_perf clock_throttle --ros-args -p rate:=200.0
else bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock; fi
for i in $(seq 200); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" && break; sleep 3; done
say "world up"
bg spawn ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN $POSE \
  sensors:=true cascade:=stages odom_tf:=false stability_guard:=true $ML ${XA:-} $FD
for i in $(seq 150); do [ $(grep -c "Configured and activated" $L/spawn.log) -ge 6 ] && break; sleep 2; done
say "robot up: $(grep -c 'Configured and activated' $L/spawn.log)/6 controllers"
# Gazebo window in its own memory cap: if it grows too big only the window closes, not the laptop
[ "${GUI:-1}" = 1 ] && QT_QPA_PLATFORM=xcb bg gui systemd-run --user --scope --quiet -p MemoryMax=5500M -p MemorySwapMax=3G gz sim -g ${GC:-}
if [[ $DEMO_WORLD = *reconf || $DEMO_WORLD = flaws ]]; then
  [ $DEMO_WORLD = flaws ] && bg perception ros2 launch masqiller_perception terrain_perception.launch.py use_sim_time:=true   # the label only (no dashboard)
  bg stack ros2 launch /home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/drv/reconf_demo.launch.py
  bg laps python3 /home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/drv/demo_reconf.py --ros-args -p use_sim_time:=true
  bg bt_status ros2 topic echo --full-length /bt/status std_msgs/msg/String
  bg rlrunner ros2 run masqiller_reconfig rl_skill_runner.py --ros-args --params-file /home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/drv/rl_runner.yaml
  bg rl_status ros2 topic echo --full-length /rl_skill/status std_msgs/msg/String
else
# Nav2 parameters: the normal file (Yosemite: the rough-terrain variant the gates use) + the controller's paths for RViz
NP=$HOME/ros2_ws/install/masqiller_navigation/share/masqiller_navigation/config/nav2_params.yaml
if [ $DEMO_WORLD = yosemite ]; then
  python3 $D/../make_rough_params.py $L/nav2_rough.yaml; NP=$L/nav2_rough.yaml; NV="$NV slam:=false"   # keep motor_variant (test lead 22:35: the overlay was dropped)
  bg maptf ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom --ros-args -p use_sim_time:=true
fi
python3 - $NP $L/nav2_demo.yaml <<'PY'
import sys, yaml
p = yaml.safe_load(open(sys.argv[1])); f = p['controller_server']['ros__parameters']['FollowPath']
f['visualize'] = f['publish_optimal_trajectory'] = True
yaml.safe_dump(p, open(sys.argv[2], 'w'), sort_keys=False)
PY
bg localization ros2 launch masqiller_navigation localization.launch.py sim:=true
bg nav ros2 launch masqiller_navigation nav.launch.py sim:=true params_file:=$L/nav2_demo.yaml $NV
bg dashboard ros2 launch masqiller_bringup field_dashboard.launch.py rviz:=false elevation:=false \
  perception:=$([ "${PERCEPTION:-1}" = 1 ] && echo true || echo false)
fi
: rviz skipped; true bg rviz ros2 run rviz2 rviz2 -d $D/$RV --ros-args -p use_sim_time:=true
: panel skipped; true bg panel python3 /home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/drv/demo_panel.py --ros-args -p use_sim_time:=true
[[ $DEMO_WORLD = *reconf || $DEMO_WORLD = flaws ]] && REC_FPS=10 EXPLAIN_KIND=$([ $DEMO_WORLD = flaws ] && echo shortcoming || echo feature) : explain skipped; true bg explain python3 /home/asus_kash/swerve_metrics/masqiller_tests/rlbridge/runs/steps_classmap_fixtip/drv/explain_window.py --ros-args -p use_sim_time:=true
[ "${TOUR:-1}" = 1 ] && [[ $DEMO_WORLD != *reconf && $DEMO_WORLD != flaws ]] && bg tour python3 $D/demo_tour.py --ros-args -p use_sim_time:=true
sleep 12; : win.py skipped
OFF='x: -2.4, y: 0.0, z: 1.8'; [[ $DEMO_WORLD = *reconf || $DEMO_WORLD = flaws ]] && OFF='x: -1.5, y: -0.55, z: 0.75'     # close, low: shows width and height
gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, follow_target: {name: \"masqiller\"}, follow_offset: {$OFF}, follow_pgain: 0.05, track_pgain: 0.05"
say "all started; logs in $L"
