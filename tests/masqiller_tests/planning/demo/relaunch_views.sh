#!/bin/bash
# relaunch_views.sh: (re)open RViz and the vision window of a running demo, e.g. after closing one. Then arranges all.
D=$HOME/swerve_metrics/masqiller_tests/planning/demo; L=$D/logs; cd $D
RV=demo.rviz; [[ "$(cat $L/world)" = *reconf || "$(cat $L/world)" = flaws ]] && RV=demo_reconf.rviz; export DEMO_WORLD=$(cat $L/world); [ "$(cat $L/world)" = yosemite ] && RV=demo_yosemite.rviz
export ROS_DOMAIN_ID=39 GZ_PARTITION=plandemo GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST QT_QPA_PLATFORM=xcb
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
P=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/config/dds/fastdds_large_data.xml
[ -f $P ] && export FASTDDS_DEFAULT_PROFILES_FILE=$P
for p in $(ps -u $USER -o pid=); do
  c=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null) || continue
  case "$c" in *"rviz2 -d $D/demo"*|*"$D/demo_panel.py"*) kill -INT $p;; esac
done; sleep 3
setsid ros2 run rviz2 rviz2 -d $D/$RV --ros-args -p use_sim_time:=true > $L/rviz.log 2>&1 < /dev/null &
setsid python3 $D/demo_panel.py --ros-args -p use_sim_time:=true > $L/panel.log 2>&1 < /dev/null &
sleep 12; python3 $D/win.py place
GZ_PARTITION=plandemo gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW, follow_target: {name: "masqiller"}, follow_offset: {x: -2.4, y: 0.0, z: 1.8}, follow_pgain: 0.05, track_pgain: 0.05'
