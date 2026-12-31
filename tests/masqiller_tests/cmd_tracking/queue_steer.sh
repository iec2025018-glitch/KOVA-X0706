#!/bin/bash
# 5:1 vs 3:1 steering, stepper model on, ROS domain 71, one sim at a time (31 Dec 2026)
cd "$(dirname "$0")"
free() { for d in /proc/[0-9]*; do grep -qz '^ROS_DOMAIN_ID=71$' $d/environ 2>/dev/null && return 1; done; return 0; }
until grep -q 'TRACK OK\|Traceback\|WORLD DIED\|no clock' results/run_oneleg_flat.log && free; do sleep 15; done
S="motor_model:=true stepper_model:=true stepper_axes:=steer steer_encoders:=true"
r() { n=$1; echo "== $(date +%T) $n"; DOM=71 timeout 2400 ./run.sh "$@" > results/run_$n.log 2>&1; echo "rc=$? $(date +%T)"; python3 analyze.py results/$n > results/analyze_$n.log 2>&1; }
for g in 3 5; do
  r st_flat_g$g flat.sdf steer 0 0.15 "$S steer_gear:=$g"
  r st_slope20_g$g slope20.sdf steer 0 0.2 "$S steer_gear:=$g"
done
echo QUEUE DONE
