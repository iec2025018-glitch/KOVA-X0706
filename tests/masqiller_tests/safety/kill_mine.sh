#!/bin/bash
# kill_mine.sh <partition>: kill every process whose environ has ROS_DOMAIN_ID=104 AND GZ_PARTITION=<partition>.
# Explicit PIDs only, after checking /proc/<pid>/environ (never pkill -f).
PART=$1; [ -z "$PART" ] && { echo "usage: kill_mine.sh <partition>"; exit 1; }
SELF=$$
for sig in INT TERM KILL; do
  found=0
  for d in /proc/[0-9]*; do
    p=${d#/proc/}; [ "$p" = "$SELF" ] && continue
    env=$(tr "\\0" "\\n" 2>/dev/null < $d/environ) || continue
    echo "$env" | grep -qx "ROS_DOMAIN_ID=104" || continue
    echo "$env" | grep -qx "GZ_PARTITION=$PART" || continue
    # never the calling shells
    case " $(ps -o comm= -p $p 2>/dev/null) " in *" bash "*|*" timeout "*) continue;; esac
    kill -$sig $p 2>/dev/null && found=1
  done
  [ $found = 0 ] && break
  sleep 3
done
