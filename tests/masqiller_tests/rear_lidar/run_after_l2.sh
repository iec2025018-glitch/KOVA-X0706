#!/bin/bash
# queue: wait for the rig cost / final-mount jobs (one sim at a time), then the rear / side / forward test, URDF defaults
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar
while pgrep -u $USER -f "^/bin/bash ./run_cde.sh" > /dev/null || pgrep -u $USER -f "^/bin/bash ./run_ab.sh" > /dev/null; do sleep 10; done
./run_rear.sh after default after_default > logs/after_default.run.log 2>&1
