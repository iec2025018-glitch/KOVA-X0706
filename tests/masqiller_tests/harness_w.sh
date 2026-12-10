#!/bin/bash
# harness_w.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Headless world + masqiller, isolated by DOM (ROS domain) / PART (gz partition); logs tagged TAG.
# Env: SENSORS=true|false, LAUNCH_EXTRA="arg:=v ...", DOM, PART, TAG
S=$HOME/swerve_metrics/masqiller_tests/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=${DOM:-67}; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=${PART:-phys}; TAG=${TAG:-$WN}
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
setsid gz sim -r -s --headless-rendering $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW sensors:=${SENSORS:-true} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac   # no follower_controller without the cascade
end=$((SECONDS+300)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN python3 "$@"; rc=$?
kill -INT -$R 2>/dev/null; sleep 3
for p in $(pgrep -f "swerve_odometry.py|swerve_driver.py|mimic_follower.py|lift_actuator.py|motor_model.py|corner_leveler.py|parameter_bridge|robot_state_publisher|spawn_masqiller.launch"); do grep -qz "ROS_DOMAIN_ID=$DOM" /proc/$p/environ 2>/dev/null && kill -9 $p; done
kill -INT -$W -$C 2>/dev/null; sleep 5; kill -9 -$R -$W -$C 2>/dev/null
exit $rc
