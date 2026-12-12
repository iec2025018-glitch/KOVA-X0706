#!/bin/bash
# stop_demo.sh: stop only the demo (processes whose environment has ROS_DOMAIN_ID=39 AND GZ_PARTITION=plandemo).
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=39 <<< "$e" && grep -qx GZ_PARTITION=plandemo <<< "$e" && echo $p; done; }
L=$(ours); [ -z "$L" ] && { echo "demo: nothing running"; exit 0; }
kill -INT $L 2>/dev/null; for i in 1 2 3 4 5 6 7 8 9 10; do sleep 1; [ -z "$(ours)" ] && break; done
L=$(ours); [ -n "$L" ] && kill -9 $L 2>/dev/null
echo "demo: stopped"
