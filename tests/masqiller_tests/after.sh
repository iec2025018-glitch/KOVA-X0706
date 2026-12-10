#!/bin/bash
# physics-only follow-ups (no sensor rendering -> no GPU memory), run while the visible Yosemite window is open
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
run() { local tag=$1; shift; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-150 || true) [$(grep -m1 -E 'controllers active|WORLD DIED' results/$tag.txt)]"; }
export DOM=74 PART=after SENSORS=false
run rubicon3 ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 physics_check.py
LAUNCH_EXTRA="payload_kg:=6" run y_pay6 ./harness_w.sh $P/yosemite_masq.sdf yosemite_real 9.5 -6.5 4.40 0.0 physics_check.py
run y_wind ./harness_w.sh $P/yosemite_masq_wind.sdf yosemite_real 9.5 -6.5 4.40 0.0 wind.py
echo AFTER_DONE
