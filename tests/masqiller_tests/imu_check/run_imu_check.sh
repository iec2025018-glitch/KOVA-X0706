#!/bin/bash
# run_imu_check.sh [source ...]   (default: gz kinematic diagnose; then the analysis)
# IMU accelerometer-source check (A8 aliasing fix), validation_courses world (light), C1 slope_10 lane.
# One headless sim per source, strictly one after the other, each through sim_gate.sh. Isolation: ROS_DOMAIN_ID=96,
# GZ_PARTITION=imu96, GZ_IP=127.0.0.1 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (gz-transport / DDS multicast broke on
# a Wi-Fi drop on 11 Dec 05:05). Cleanup kills only processes whose /proc/<pid>/environ carries BOTH this domain and
# partition, by PID, never the runner itself or its ancestors (no pkill -f / pgrep -f).
# Robot: default spawn + the user's motor (motor_model:=true -> motor_model.yaml default jgb37_520_12v_330rpm),
# sensor_noise:=off (so the accel source is the only difference), imu_filter:=true (/imu/data_filtered is evaluated),
# cameras / lidars / ToF dropped (not needed, saves memory). diagnose also writes the 1 kHz per-step debug CSV.
# Analysis only (no sim): ANALYZE_ONLY=1 ./run_imu_check.sh
D=$HOME/swerve_metrics/masqiller_tests/imu_check; R=$D/results; L=$D/logs; mkdir -p $R $L
SOURCES=${*:-gz kinematic diagnose}
WN=validation_courses
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
SDF=$SH/worlds/validation/validation_courses.sdf
PART=imu96; DOM=96

kill_mine() {
  local self=$$ anc=" " p=$$ sig d pid env found
  while [ -n "$p" ] && [ "$p" -gt 1 ]; do anc="$anc$p "; p=$(ps -o ppid= -p $p 2>/dev/null | tr -d ' '); done
  for sig in INT TERM KILL; do
    found=0
    for d in /proc/[0-9]*; do
      pid=${d#/proc/}
      case "$anc" in *" $pid "*) continue;; esac
      env=$( (tr '\0' '\n' < $d/environ) 2>/dev/null) || continue
      echo "$env" | grep -qx "ROS_DOMAIN_ID=$DOM" || continue
      echo "$env" | grep -qx "GZ_PARTITION=$PART" || continue
      kill -$sig $pid 2>/dev/null && found=1
    done
    [ $found = 0 ] && break
    sleep 4
  done
}

run_one() {
  local SRC=$1 EXTRA="" W
  [ "$SRC" = diagnose ] && { rm -f $R/diagnose_steps.csv $R/diagnose_steps.csv.gz; EXTRA="imu_accel_debug_csv:=$R/diagnose_steps.csv"; }
  echo "$(date +%T) [$SRC] waiting for sim_gate"
  $HOME/swerve_metrics/masqiller_tests/sim_gate.sh 5000 || return 1
  echo "$(date +%T) [$SRC] go"
  (
    source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
    export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export GZ_SIM_RESOURCE_PATH=$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
    export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    setsid gz sim -r -s --headless-rendering $SDF > $L/world_$SRC.log 2>&1 &
    W=$!
    # only /clock is bridged: the GT pose is read by the test straight from gz-transport (the ros_gz Pose_V ->
    # TFMessage bridge drops the pose names)
    setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $L/bridge_$SRC.log 2>&1 &
    end=$((SECONDS+400))
    until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
      sleep 3; kill -0 $W 2>/dev/null || { echo "[$SRC] WORLD DIED"; exit 1; }
    done
    echo "$(date +%T) [$SRC] world up"
    setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=-2.0 y:=5.0 z:=0.12 yaw:=0 \
      sensors:=true drop_sensors:=tof,d435i,lidar,camera motor_model:=true sensor_noise:=off imu_filter:=true \
      imu_accel_source:=$SRC $EXTRA > $L/spawn_$SRC.log 2>&1 &
    end=$((SECONDS+300))
    until [ $(grep -c "Configured and activated" $L/spawn_$SRC.log) -ge 6 ] || [ $SECONDS -gt $end ]; do sleep 2; done
    echo "$(date +%T) [$SRC] controllers active: $(grep -c 'Configured and activated' $L/spawn_$SRC.log)"
    grep -m3 -i "kinematicimu\|IMU accel" $L/spawn_$SRC.log $L/world_$SRC.log
    sleep 5
    timeout 900 python3 $D/imu_check_test.py run --source $SRC --out $R/imu_$SRC.npz 2>&1 | tee $L/test_$SRC.log | grep -v "^\[INFO\].*GT x" | tail -5
  )
  rc=$?
  kill_mine
  [ -f $R/diagnose_steps.csv ] && [ "$SRC" = diagnose ] && gzip -f $R/diagnose_steps.csv
  echo "$(date +%T) [$SRC] done rc=$rc"
  sleep 10
}

trap kill_mine EXIT
if [ "${ANALYZE_ONLY:-0}" != 1 ]; then
  for s in $SOURCES; do run_one $s; done
fi
trap - EXIT
ARGS=""; for s in gz kinematic diagnose; do [ -f $R/imu_$s.npz ] && ARGS="$ARGS --run $s=$R/imu_$s.npz"; done
[ -f $R/diagnose_steps.csv.gz ] && ARGS="$ARGS --steps $R/diagnose_steps.csv.gz"
python3 $D/imu_check_test.py analyze $ARGS --json $R/imu_check.json --table $R/table.md 2>&1 | tee $R/analysis.txt
echo IMU_CHECK_DONE
