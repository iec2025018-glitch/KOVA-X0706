#!/bin/bash
# safety_sim.sh <tag> <x> <y> <z> <yaw> "<spawn args>" <test.py> : one headless masqiller_test world + masqiller,
# ROS_DOMAIN_ID=104, GZ_PARTITION=safety_<tag>, gated by sim_gate.sh. Cleanup kills only processes whose environ
# carries this domain AND partition (kill_mine.sh), never by name.
TAG=$1; X=$2; Y=$3; Z=$4; YAW=$5; SPAWN=$6; TEST=$7
D=$HOME/swerve_metrics/masqiller_tests/safety; L=$D/logs; mkdir -p $L $D/results
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=104 GZ_PARTITION=safety_$TAG
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
SDF=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
WN=masqiller_test
export GZ_SIM_RESOURCE_PATH=$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
cleanup() { $D/kill_mine.sh safety_$TAG; }
trap cleanup EXIT
setsid gz sim -r -s --headless-rendering $SDF > $L/world_$TAG.log 2>&1 &
W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /world/$WN/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
  --ros-args -r /world/$WN/dynamic_pose/info:=/gt/poses > $L/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW $SPAWN > $L/spawn_$TAG.log 2>&1 &
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $L/spawn_$TAG.log) -ge 6 ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $L/spawn_$TAG.log)"
sleep 5
shift 7
python3 $D/$TEST "$@"
