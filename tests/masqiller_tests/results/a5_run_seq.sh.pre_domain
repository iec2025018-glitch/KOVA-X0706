#!/bin/bash
# run_seq.sh "TAG|PLAN|LAUNCH_EXTRA|x y z yaw|extra env" ...   one headless sim at a time, domain 110 / partition a110
# waits until `free -m` available >= 7500 MB before each run. Output: a5/results/run_<TAG>.out
cd ~/swerve_metrics/masqiller_tests
WORLD_SDF=~/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
for spec in "$@"; do
  IFS='|' read -r tag plan extra pose envx <<< "$spec"
  until [ "$(free -m | awk '/^Mem:/{print $7}')" -ge 7500 ]; do echo "low memory, waiting"; sleep 60; done
  echo "== $tag ($(date +%T))"
  env $envx DOM=110 PART=a110 TAG=$tag SENSORS=false LAUNCH_EXTRA="$extra" PLAN=$plan timeout 900 \
    ./harness_w.sh $WORLD_SDF masqiller_test $pose a5/drive_test.py > a5/results/run_$tag.out 2>&1
  grep -c REPORT a5/results/run_$tag.out
done
