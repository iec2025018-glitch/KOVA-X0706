#!/bin/bash
# 11 Dec: one-off yospen queue for rock_hit3 (yos_queue2.sh-style, same env): yos_rock_test.py now places the robot
# 0.20 m from each rock face, drives up to 15 s, and reports FAIL / INVALID (never reached) / PASS honestly.
P=$HOME/swerve_metrics/masqiller_tests; cd $P
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
while read -r tag py sdf wn x y z yaw rest; do
  [ -z "$tag" ] && continue
  SIM_GATE_HEAVY=1 $P/sim_gate.sh 7500; g=$?; [ $g = 0 ] || { echo "$(date +%T) $tag: sim_gate rc=$g"; continue; }
  echo "$(date +%T) start $tag (avail $(free -m | awk '/Mem:/{print $7}') MB)"
  env DOM=96 PART=yospen_$tag TAG=yospen_$tag CASE=$tag SENSORS=false $rest timeout 1500 ./harness_yos.sh $sdf $wn $x $y $z $yaw $py > results/yospen_$tag.txt 2>&1
  rc=$?
  echo "$(date +%T) $tag rc=$rc: $(grep -o 'REPORT.*' results/yospen_$tag.txt | python3 -c 'import sys,json; r=json.loads(sys.stdin.read()[7:]); print(r["result"], {k: (v["result"], v["outcome"], v.get("clear_min"), v.get("slip")) for k, v in r["sites"].items()})' 2>/dev/null || tail -2 results/yospen_$tag.txt | tr '\n' ' ')"
done < $P/yospen/queue3.txt
echo QUEUE3_DONE
