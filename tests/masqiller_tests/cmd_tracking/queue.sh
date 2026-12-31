#!/bin/bash
cd "$(dirname "$0")"
r() { n=$1; [ -f results/$n.json ] && return; echo "== $(date +%T) $n"; timeout 2400 ./run.sh "$@" > results/run_$n.log 2>&1; echo "rc=$? $(date +%T)"; python3 analyze.py results/$n > results/analyze_$n.log 2>&1; }
r flat flat.sdf full 0 0.15 "motor_model:=true" graph
r flat_stepper flat.sdf full 0 0.15 "motor_model:=true stepper_model:=true steer_encoders:=true lift_encoders:=true"
r slope10 slope10.sdf slope 0 0.18 "motor_model:=true"
r slope20 slope20.sdf slope 0 0.2 "motor_model:=true"
r payload6 flat.sdf slope 0 0.15 "motor_model:=true payload_kg:=6"
echo QUEUE DONE
