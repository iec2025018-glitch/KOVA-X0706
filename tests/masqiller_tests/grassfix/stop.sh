#!/bin/bash
# stop.sh <log dir>: TERM (then KILL) the process groups listed in <log dir>/pids, only if their environment shows
# ROS_DOMAIN_ID=41 and GZ_PARTITION=grassfix (never anything else).
L=$1; [ -f "$L/pids" ] || exit 0
mine() { tr '\0' '\n' < /proc/$1/environ 2>/dev/null | grep -qx 'ROS_DOMAIN_ID=41' && tr '\0' '\n' < /proc/$1/environ 2>/dev/null | grep -qx 'GZ_PARTITION=grassfix'; }
for sig in TERM KILL; do
  for p in $(cat $L/pids); do
    for q in $(ps -eo pid=,pgid= | awk -v g=$p '$2==g{print $1}'); do mine $q && kill -$sig $q 2>/dev/null; done
  done
  sleep 5
done
exit 0
