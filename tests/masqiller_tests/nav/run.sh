#!/bin/bash
# run.sh <tag> <test.py> [x y z yaw] : one headless flat-world sim (domain 16x) after the memory/GPU gate.
# Env: DOM (160-169, default 163), PART, LAUNCH_EXTRA, SENSORS, WORLD_SDF, WORLD_NAME
P=$HOME/swerve_metrics/masqiller_tests; N=$P/nav; mkdir -p $N/results
TAG=$1; TEST=$2; X=${3:-0}; Y=${4:--3.5}; Z=${5:-0.12}; YAW=${6:-0}
export DOM=${DOM:-163}; export PART=${PART:-a${DOM}} TAG SENSORS=${SENSORS:-true}
export LAUNCH_EXTRA=${LAUNCH_EXTRA:-"drop_sensors:=d435i cascade:=stages odom_tf:=false"}
[ $DOM -ge 160 ] && [ $DOM -le 169 ] || { echo "bad DOM"; exit 2; }
SDF=${WORLD_SDF:-$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf}
WN=${WORLD_NAME:-masqiller_test}
while true; do
  MEM=$(free -m | awk '/^Mem:/{print $7}'); GPU=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
  [ "$MEM" -ge 7500 ] && [ "$GPU" -ge 900 ] && break
  echo "$(date +%T) waiting: mem avail $MEM MB, gpu free $GPU MB"; sleep 60
done
echo "$(date +%T) start $TAG (mem $MEM, gpu $GPU)"
cd $N && timeout 2400 $P/harness_w.sh $SDF $WN $X $Y $Z $YAW $N/$TEST > $N/results/$TAG.txt 2>&1
RC=$?
# safety net (e.g. after the timeout): anything still running in OUR domain, by PID, environ-checked
L=""; for p in $(ls /proc | grep -E '^[0-9]+$'); do grep -qzx "ROS_DOMAIN_ID=$DOM" /proc/$p/environ 2>/dev/null && L="$L $p"; done
if [ -n "$L" ]; then echo "cleanup:$L"; for p in $L; do kill -INT $p 2>/dev/null; done; sleep 6
  for p in $L; do [ -d /proc/$p ] && grep -qzx "ROS_DOMAIN_ID=$DOM" /proc/$p/environ 2>/dev/null && kill -9 $p; done; fi
echo "$(date +%T) done $TAG rc=$RC"; grep -c '^REPORT' $N/results/$TAG.txt
