#!/bin/bash
# Tip-over reproduction on the Bullet contact checker (wheels no longer sink), after tip_runs.sh
P=$HOME/swerve_metrics/masqiller_tests; cd $P
until grep -q TIP_DONE results_tip.log 2>/dev/null; do sleep 30; done
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=88 PART=tipb LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2"
for c in isolated full; do CASE=$c run tipb_$c ./harness_w.sh $P/rubicon_bullet.sdf challenge -6.5 -2.5 4.1 1.5708 tip_repro.py; mv -f results/tip_$c.csv results/tipb_$c.csv 2>/dev/null; done
echo TIPB_DONE
