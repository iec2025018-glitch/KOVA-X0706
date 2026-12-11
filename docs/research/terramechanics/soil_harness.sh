#!/bin/bash
# soil_harness.sh <world.sdf> <world_name> <x> <y> <z> <yaw> <test.py> [args]
# Copy of research/rq2_pilot/rq2_harness.sh for the soil-model tests. ROS_DOMAIN_ID 24, GZ_PARTITION soil_<TAG>.
# Cleanup: no pkill / pgrep -f; processes are found by scanning /proc/<pid>/cmdline and killed only if their environ
# has exactly our ROS_DOMAIN_ID AND GZ_PARTITION.
# Env: TAG (required, short), SENSORS (false), LAUNCH_EXTRA, MINMEM (7500)
S=$HOME/swerve_metrics/research/terramechanics/logs; mkdir -p $S
SDF=$1; WN=$2; X=$3; Y=$4; Z=$5; YAW=$6; shift 6
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=24; TAG=${TAG:?set TAG}; PART=soil_$TAG; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART
export GZ_IP=${GZ_IP:-127.0.0.1} ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}   # survive Wi-Fi drops
export MASQILLER_ELECTRONICS=true          # + electronics (URDF option): 0.42 kg battery small / 0.63 kg large (MASQILLER_BATTERY)
MINMEM=${MINMEM:-7500}
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh $MINMEM || exit 1   # shared machine-wide launch gate
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
setsid gz sim -r -s $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 & C=$!
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do sleep 3; kill -0 $W || { echo WORLD DIED; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=$X y:=$Y z:=$Z yaw:=$YAW sensors:=${SENSORS:-false} ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 & R=$!
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+900)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC"
WORLD=$WN TAG=$TAG timeout ${TEST_TIMEOUT:-3000} python3 "$@"; rc=$?
ours() {   # PIDs whose environ has exactly our domain and partition and whose cmdline matches $1 (regex)
  for d in /proc/[0-9]*; do p=${d#/proc/}
    tr '\0' '\n' 2>/dev/null < $d/environ | grep -qx "ROS_DOMAIN_ID=$DOM" || continue   # 2>/dev/null first: silences EACCES
    tr '\0' '\n' 2>/dev/null < $d/environ | grep -qx "GZ_PARTITION=$PART" || continue
    tr '\0' ' ' 2>/dev/null < $d/cmdline | grep -qE "$1" && echo $p
  done; }
for p in $(ours "ros2 launch swerve_sim_env spawn_masqiller"); do kill -INT $p 2>/dev/null; done; sleep 3
for p in $(ours "soil_contact.py|swerve_odometry.py|swerve_driver.py|mimic_follower.py|lift_actuator.py|motor_model.py|corner_leveler.py|parameter_bridge|robot_state_publisher|spawn_masqiller.launch|controller_manager/spawner|masq_grip.py"); do kill -9 $p 2>/dev/null; done
for p in $(ours "gz sim|gz-sim|ruby|parameter_bridge"); do kill -INT $p 2>/dev/null; done; sleep 5
for p in $(ours "gz sim|gz-sim|ruby|parameter_bridge|ros2 launch|python3"); do kill -9 $p 2>/dev/null; done
exit $rc
