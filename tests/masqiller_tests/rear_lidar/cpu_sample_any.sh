#!/bin/bash
# cpu_sample.sh OUT: every 10 s, cumulative CPU ticks of every domain-42 / rearlidar process (pid comm args) -> OUT
OUT=$1; : > $OUT
while true; do
  t=$(date +%s.%N)
  for p in $(ps -u $USER -o pid=); do e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
    grep -qx ROS_DOMAIN_ID=$ROS_DOMAIN_ID <<< "$e" && grep -qx GZ_PARTITION=$GZ_PARTITION <<< "$e" || continue
    s=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null) || continue
    a=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-160)
    echo "$t $p $s $a" >> $OUT
  done
  [ -f $OUT.stop ] && break
  sleep 10
done
