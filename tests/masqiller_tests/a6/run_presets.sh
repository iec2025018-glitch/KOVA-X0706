#!/bin/bash
# Run grip_test.py for each preset given (one sim at a time; waits for >= 7500 MB available before each).
cd ~/swerve_metrics/masqiller_tests
for S in "$@"; do
  until [ $(free -m | awk '/Mem/{print $7}') -ge 7500 ]; do echo "low mem, waiting"; sleep 60; done
  T=${S//,/_}
  DOM=${DOM:-121} PART=${PART:-a121} SENSORS=false TAG=a6_$T SURFACE=$S LAUNCH_EXTRA="surface:=$S" \
    timeout 1500 ./harness_w.sh $PWD/a6/flat_grip.sdf masqiller_test -8 -6 0.12 0 a6/grip_test.py > a6/run_$T.out 2>&1
  echo "$S rc=$? $(grep -c REPORT a6/run_$T.out)"
  for d in /proc/[0-9]*; do grep -qz "^ROS_DOMAIN_ID=${DOM:-121}$" $d/environ 2>/dev/null && echo "leftover ${d#/proc/}"; done
done
