#!/bin/bash
# drive_manual.sh : empty flat world + masqiller, you drive with the keyboard (window + teleop in this terminal).
#   FORK=1 makes the fork plate solid.   HEADLESS=1 no window (for checking the script).   Ctrl-C stops everything.
N=$HOME/swerve_metrics/masqiller_tests/night25; SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${DOM:-42} GZ_PARTITION=manual$$ GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_SIM_RESOURCE_PATH=$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
[ "${FORK:-0}" = 1 ] && export MASQILLER_FORK_COLLISION=true
G=""; [ "${HEADLESS:-0}" = 1 ] && G=-s
setsid gz sim -r $G $N/flat_clean.sdf > /tmp/manual_world.log 2>&1 & W=$!
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=masqiller_test x:=0 y:=0 z:=0.12 yaw:=0 sensors:=false motor_model:=true > /tmp/manual_spawn.log 2>&1 & R=$!
trap 'kill -INT -$R -$W 2>/dev/null; sleep 5; kill -9 -$R -$W 2>/dev/null' EXIT
until [ "$(grep -c 'Configured and activated' /tmp/manual_spawn.log)" -ge 6 ]; do sleep 2; kill -0 $W || { echo "Gazebo stopped, see /tmp/manual_world.log"; exit 1; }; done
echo "Ready. i/, forward/back, j/l turn, Shift+J/L sideways, k stop, q/z faster/slower."
if [ "${HEADLESS:-0}" = 1 ]; then echo HEADLESS_OK; else ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.8; fi
