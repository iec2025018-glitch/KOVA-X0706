#!/bin/bash
# killpart.sh <partition>: SIGINT then SIGKILL every PID whose environ holds exactly ROS_DOMAIN_ID=${RECONF_DOMAIN:-34} (default 34; was 111) AND GZ_PARTITION=<partition>
P=$1; [ -n "$P" ] || exit 2
ours() { for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$$" ] && continue; [ "$p" = "$BASHPID" ] && continue
  e=$(tr '\0' '\n' < $d/environ 2>/dev/null) || continue
  grep -qx "ROS_DOMAIN_ID=${RECONF_DOMAIN:-34}" <<< "$e" && grep -qx "GZ_PARTITION=$P" <<< "$e" && echo $p; done 2>/dev/null; }
L=$(ours); [ -z "$L" ] && exit 0; kill -INT $L 2>/dev/null; sleep 4; L=$(ours); [ -n "$L" ] && kill -9 $L 2>/dev/null; exit 0
