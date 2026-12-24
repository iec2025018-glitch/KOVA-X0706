#!/bin/bash
export ROS_DOMAIN_ID=46 GZ_PARTITION=rtfmicro ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/lyrical/setup.bash; cd $(dirname $0)
for case in "425 0.001 default" "425 0.001 events" "85 0.005 default" "85 0.005 events"; do
  set -- $case
  python3 clockpub.py $1 $2 & CP=$!; sleep 2
  python3 trivial.py $3 > out.txt & TP=$!; sleep 3
  a=$(awk '{print $14+$15}' /proc/$TP/stat); sleep 15; b=$(awk '{print $14+$15}' /proc/$TP/stat)
  echo "clock ${1}Hz-wall step $2 exec $3: cpu $(echo "($b-$a)/100/15*100" | bc -l | cut -c1-5) %"
  kill $TP $CP; wait 2>/dev/null; sleep 1
done
