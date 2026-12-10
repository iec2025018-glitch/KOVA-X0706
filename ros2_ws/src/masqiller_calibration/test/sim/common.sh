# common.sh: sourced by the run_*.sh harnesses. Domain 105, GZ_PARTITION=calib_<tag>; kills only what it started
# (process groups by PID) plus an environ-checked sweep of this domain + partition.
export ROS_DOMAIN_ID=105
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
T=$H/tools
PKG=$(cd "$H/../.." && pwd)
L=${CALIB_LOG_DIR:-$HOME/swerve_metrics/calibration/logs}; mkdir -p $L
PIDS=""
start_bg() {   # start_bg <logname> <cmd...>   (own process group)
  local log=$1; shift
  setsid "$@" > $L/$log.log 2>&1 &
  PIDS="$PIDS $!"
}
cleanup() {
  for p in $PIDS; do kill -INT -$p 2>/dev/null; done; sleep 4
  for p in $PIDS; do kill -9 -$p 2>/dev/null; done
  local P=""
  for p in $(ls /proc | grep -E '^[0-9]+$'); do
    grep -qzx "ROS_DOMAIN_ID=105" /proc/$p/environ 2>/dev/null && grep -qzx "GZ_PARTITION=$GZ_PARTITION" /proc/$p/environ 2>/dev/null \
      && [ $p != $$ ] && [ "$(cat /proc/$p/comm 2>/dev/null)" != sleep ] && P="$P $p"
  done
  [ -n "$P" ] && { echo "cleanup sweep:$P"; for p in $P; do kill -9 $p 2>/dev/null; done; }
}
ros_env() {
  source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
  export GZ_SIM_RESOURCE_PATH=$HOME/ros2_ws/install/masqiller_description/share
  export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  export CALIB_SIM_TIME=1
  export PYTHONPATH=$PKG:${PYTHONPATH:-}
}
wait_world() {  # wait_world <world_name> <gz pid>
  local end=$((SECONDS+300))
  until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$1/set_pose$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $2 2>/dev/null || return 1; done
}
