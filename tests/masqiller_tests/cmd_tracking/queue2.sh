#!/bin/bash
cd "$(dirname "$0")"
until grep -q 'QUEUE DONE' results/queue.log 2>/dev/null; do sleep 30; done
[ -f results/combo.json ] || { echo "== $(date +%T) combo"; timeout 2400 ./run.sh combo flat.sdf combo 0 0.15 "motor_model:=true" > results/run_combo.log 2>&1; echo rc=$?; python3 analyze.py results/combo > results/analyze_combo.log 2>&1; }
echo QUEUE2 DONE
