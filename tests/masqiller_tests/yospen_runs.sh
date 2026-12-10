#!/bin/bash
# Yosemite wheel penetration, ODE vs Bullet collision detector (DOM 96, PART yospen*). Usage: yospen_runs.sh [case ...]
P=$HOME/swerve_metrics/masqiller_tests; cd $P; mkdir -p results
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 7500 ]; do sleep 20; done; }
declare -A POSE=([meadow]="9.5 -6.5 4.40 0.0" [granite]="-78.0 295.5 4.93 0.0")
export DOM=96 SENSORS=false
for c in "$@"; do  # c = <det>_<site>
  det=${c%_*}; site=${c#*_}; waitmem
  PART=yospen_$c TAG=yospen_$c CASE=$c SITE=$site timeout 1500 ./harness_yos.sh $P/yospen/yos_$det.sdf yosemite_real ${POSE[$site]} yos_pen_test.py > results/yospen_$c.txt 2>&1
  echo "$c: $(grep -o 'REPORT.*' results/yospen_$c.txt || tail -2 results/yospen_$c.txt)"
done
echo YOSPEN_DONE
