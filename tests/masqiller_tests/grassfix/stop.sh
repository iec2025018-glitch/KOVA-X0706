#!/bin/bash
# stop.sh <log dir>: TERM (then KILL) the process groups listed in <log dir>/pids, only if their environment shows the
# run's own ROS_DOMAIN_ID and GZ_PARTITION (from <log dir>/env; default 41 / grassfix) -- never anything else.
L=$1; [ -f "$L/pids" ] || exit 0
D=41; G=grassfix; [ -f "$L/env" ] && { D=$(sed -n 's/.*ROS_DOMAIN_ID=\([0-9]*\).*/\1/p' $L/env); G=$(sed -n 's/.*GZ_PARTITION=\([A-Za-z0-9_]*\).*/\1/p' $L/env); }
[ -n "$D" ] && [ -n "$G" ] || exit 1
mine() { tr '\0' '\n' < /proc/$1/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$D" && tr '\0' '\n' < /proc/$1/environ 2>/dev/null | grep -qx "GZ_PARTITION=$G"; }
for sig in TERM KILL; do
  for p in $(cat $L/pids); do
    for q in $(ps -eo pid=,pgid= | awk -v g=$p '$2==g{print $1}'); do mine $q && kill -$sig $q 2>/dev/null; done
  done
  sleep 5
done
exit 0
