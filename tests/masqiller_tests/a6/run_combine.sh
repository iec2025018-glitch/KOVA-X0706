#!/bin/bash
# Robot-free contact check: runs a6_combine.sdf headless (partition a120) and prints model y-drift vs sim time.
export GZ_PARTITION=${PART:-a120} ROS_DOMAIN_ID=${DOM:-120}
WORLD=${1:-a6_combine.sdf}; WN=${2:-a6_combine}; MODELS=${MODELS:-"box_a box_b box_c box_d cart_plain cart_ws"}
setsid gz sim -s -r $WORLD > /tmp/claude-1000/s/866732605056/scratchpad/combine_$WN.log 2>&1 & W=$!
end=$((SECONDS+60)); until timeout 5 gz service -l 2>/dev/null | grep -q "^/world/$WN/scene/info$" || [ $SECONDS -gt $end ]; do sleep 1; done
simt() { timeout 5 gz topic -e -n 1 -t /world/$WN/stats | awk '/^sim_time/{f=1;next} f&&/^ *sec:/{s=$2} f&&/nsec:/{n=$2} f&&/^}/{print s+n*1e-9; exit}'; }
pose() { gz model -m $1 -p 2>/dev/null | grep -E '^\s*\[[-0-9.e ]+\]\s*$' | sed -n 1p | tr -d '[]'; }
for k in 0 1 2; do
  echo "t_sim=$(simt)"; for m in $MODELS; do echo "  $m $(pose $m)"; done
  [ $k -lt 2 ] && sleep ${DT:-6}
done
${EXTRA_CMD:-true}
kill -INT -$W 2>/dev/null; sleep 2
# setsid may fork: kill whatever still runs in this partition + domain (explicit PIDs, environ checked)
for d in /proc/[0-9]*; do grep -qz "^GZ_PARTITION=$GZ_PARTITION$" $d/environ 2>/dev/null && grep -qz "^ROS_DOMAIN_ID=$ROS_DOMAIN_ID$" $d/environ 2>/dev/null && kill -9 ${d#/proc/} 2>/dev/null; done
grep -i -E "error|warn|slip" /tmp/claude-1000/s/866732605056/scratchpad/combine_$WN.log | head -20
