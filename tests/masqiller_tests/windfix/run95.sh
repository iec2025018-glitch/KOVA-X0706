#!/bin/bash
# windfix verification (11 Dec): ONE light sim (flat_wind.sdf, world masqiller_test) via the shared sim gate:
# 1) probe.py  - which ApplyLinkWrench request moves the robot; gz model -p vs pose/info stream
# 2) wind_new.py - the patched wind test (REPORT line)
# Isolated: ROS_DOMAIN_ID=95, GZ_PARTITION=wind95, localhost-only discovery (GZ_IP, ROS_AUTOMATIC_DISCOVERY_RANGE).
# Cleanup kills only PIDs whose environ carries BOTH ROS_DOMAIN_ID=95 and GZ_PARTITION=wind95.
P=$HOME/swerve_metrics/masqiller_tests; WF=$P/windfix
S=$P/logs; TAG=wind95; WN=masqiller_test
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=95 GZ_PARTITION=wind95 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cleanup() {
  local L="" d p
  for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$$" ] && continue
    grep -qz "^ROS_DOMAIN_ID=95\$" $d/environ 2>/dev/null && grep -qz "^GZ_PARTITION=wind95\$" $d/environ 2>/dev/null && L="$L $p"
  done
  [ -z "$L" ] && return
  echo "cleanup:$L"
  for p in $L; do kill -INT $p 2>/dev/null; done; sleep 6
  for p in $L; do [ -d /proc/$p ] && grep -qz "^GZ_PARTITION=wind95\$" /proc/$p/environ 2>/dev/null && kill -9 $p 2>/dev/null; done
}
trap 'echo interrupted; cleanup; exit 130' INT TERM
echo "$(date +%T) waiting for sim gate"
$P/sim_gate.sh 7500 || { echo "gate failed"; exit 1; }
echo "$(date +%T) gate go"
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
T0=$SECONDS
setsid gz sim -v 4 -r -s --headless-rendering $P/flat_wind.sdf > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after $((SECONDS-T0))s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=-8 y:=-6 z:=0.12 yaw:=0 sensors:=false > $S/spawn_$TAG.log 2>&1 &
end=$((SECONDS+400)); until [ "$(grep -c 'Configured and activated' $S/spawn_$TAG.log)" -ge 6 ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/6"
sleep 5
echo "--- probe"
WORLD=$WN timeout 900 python3 $WF/probe.py 2>&1; echo "probe rc $?"
echo "--- wind_new"
WORLD=$WN PYTHONPATH=$P:$PYTHONPATH timeout 1500 python3 $WF/wind_new.py 2>&1; echo "wind_new rc $?"
echo "--- world log: ApplyLinkWrench lines"
grep -aiE 'applylinkwrench|wrench|entity not found|\[Err\]|\[error\]' $S/world_$TAG.log | grep -av 'Applying wrench' | head -30
echo "applying-lines: $(grep -ac 'Applying wrench' $S/world_$TAG.log)"; grep -a -m2 'Applying wrench' $S/world_$TAG.log
cleanup
echo RUN95_DONE
