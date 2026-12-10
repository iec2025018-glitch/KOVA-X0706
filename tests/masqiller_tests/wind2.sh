#!/bin/bash
# Wind re-test with the force on the right link (flat world), after the slope runs
P=$HOME/swerve_metrics/masqiller_tests; cd $P
until grep -q SLOPE_DONE results_slope.log 2>/dev/null; do sleep 30; done
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
waitmem; export DOM=92 PART=wind2 SENSORS=false TAG=wind2
timeout 1500 ./harness_w.sh $P/flat_wind.sdf masqiller_test -8 -6 0.12 0 wind.py > results/wind2.txt 2>&1
echo "wind2: $(grep -o 'REPORT.*' results/wind2.txt || tail -2 results/wind2.txt)"; echo WIND2_DONE
