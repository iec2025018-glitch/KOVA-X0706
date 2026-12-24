#!/bin/bash
# sw_harness.sh <test.py> : one headless stuck_wheel world + masqiller, ROS_DOMAIN_ID 43 / GZ_PARTITION stuckwheel.
# Copy of research/rq2_pilot/rq2_harness.sh. Cleanup: no pkill / pgrep -f; PIDs found by scanning /proc and killed only if
# their environ holds exactly ROS_DOMAIN_ID=43 AND GZ_PARTITION=stuckwheel. One run at a time (same partition).
# Env: TAG (log suffix), LAUNCH_EXTRA ("arg:=v ..."), plus the test's env (TRIALS, MOTOR, OUT ...)
D=$(cd "$(dirname "$0")" && pwd); S=$D/logs; mkdir -p $S   # rig dir (24 Dec: masqiller_tests/stuck_wheel, synced to laptop 2)
SDF=$D/worlds/${SW_WORLD:-stuck_wheel}.sdf; WN=${SW_WORLD:-stuck_wheel}; TAG=${TAG:-run}   # SW_WORLD=ditch_cross for the ditch test
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
DOM=${SW_DOM:-43}; PART=${SW_PART:-stuckwheel}   # laptop 2: run_remote's slot domain / partition
export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# SKIP list (24 Dec): a TAG listed in $D/.skip_tags is not run (superseded by the paper matrix, run_paper.sh)
grep -qx "$TAG" $D/.skip_tags 2>/dev/null && { echo "$(date +%T) $TAG skipped (.skip_tags)"; exit 0; }
# NOT-BEFORE hold (24 Dec, coordinator: Yosemite priority test): epoch in $D/.not_before; no new sim starts earlier.
NB=$(cat $D/.not_before 2>/dev/null); while [ -n "$NB" ] && [ $(date +%s) -lt $NB ]; do echo "$(date +%T) held until $(date -d @$NB +%T)"; sleep 60; NB=$(cat $D/.not_before 2>/dev/null); done
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 5000 || exit 1
# motor variant (24 Dec): comparison labels are pinned explicitly so a change of the yaml default cannot relabel them;
# MOTOR=default uses the yaml default. The variant actually used is read right before launch and exported to the test.
YDEF=$(grep -m1 -E '^  variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}')
case "$MOTOR" in
  m330) LAUNCH_EXTRA="$LAUNCH_EXTRA motor_variant:=jgb37_520_12v_330rpm";;
  m107enc) case "$LAUNCH_EXTRA" in *motor_variant:=*) ;; *) LAUNCH_EXTRA="$LAUNCH_EXTRA motor_variant:=jgb37_520_12v_107rpm_enc";; esac;;
esac
MV=$(echo "$LAUNCH_EXTRA" | grep -oE 'motor_variant:=[^ ]+' | tail -1 | cut -d= -f2); export MOTOR_VARIANT_USED=${MV:-$YDEF} MOTOR_YAML_DEFAULT=$YDEF
echo "motor variant used: $MOTOR_VARIANT_USED (yaml default $YDEF) launch: $LAUNCH_EXTRA"
SECONDS=0; echo "$(date +%T) start $TAG"
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
ours() {
  for d in /proc/[0-9]*; do p=${d#/proc/}
    [ "$p" = "$$" ] && continue; [ "$p" = "$BASHPID" ] && continue
    e=$(tr '\0' '\n' 2>/dev/null < $d/environ) || continue
    grep -qx "ROS_DOMAIN_ID=$DOM" <<< "$e" && grep -qx "GZ_PARTITION=$PART" <<< "$e" && echo $p
  done; }
cleanup() {
  L=$(ours); [ -z "$L" ] && return
  kill -INT $L 2>/dev/null; sleep 8
  L=$(ours); [ -n "$L" ] && { echo "cleanup (KILL):" $L; kill -9 $L 2>/dev/null; sleep 1; }
}
trap 'cleanup; exit 130' INT TERM
# memory cap (24 Dec 23:10, after the OOM freeze): every gz launch in a 4.5 GB scope when systemd-run works here
MEMWRAP=""; systemd-run --user --scope -q -p MemoryMax=4500M true >/dev/null 2>&1 && MEMWRAP="systemd-run --user --scope -q -p MemoryMax=4500M"
setsid $MEMWRAP gz sim -r -s $SDF > $S/world_$TAG.log 2>&1 & W=$!
setsid ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock > $S/clock_$TAG.log 2>&1 &
end=$((SECONDS+400)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" || [ $SECONDS -gt $end ]; do
  sleep 3; kill -0 $W 2>/dev/null || { echo WORLD DIED; cleanup; exit 1; }; done
echo "world up after ${SECONDS}s"
setsid ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN x:=-0.05 y:=0.0 z:=0.17 yaw:=0 \
  sensors:=false ${LAUNCH_EXTRA:-} > $S/spawn_$TAG.log 2>&1 &
NC=6; case " ${LAUNCH_EXTRA:-} " in *" cascade:=false "*) NC=5;; esac
end=$((SECONDS+500)); until [ $(grep -c "Configured and activated" $S/spawn_$TAG.log) -ge $NC ] || [ $SECONDS -gt $end ]; do sleep 2; done
echo "controllers active: $(grep -c 'Configured and activated' $S/spawn_$TAG.log)/$NC after ${SECONDS}s"
WORLD=$WN timeout ${TEST_TIMEOUT:-4000} python3 "$@"; rc=$?
cleanup
echo "$(date +%T) done $TAG rc=$rc after ${SECONDS}s"
exit $rc
