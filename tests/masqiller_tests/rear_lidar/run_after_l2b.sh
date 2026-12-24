#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar
while pgrep -u $USER -f "^/bin/bash ./run_rest.sh" > /dev/null; do sleep 10; done
./cpu_sample.sh $PWD/logs/after_default2_cpu.txt & S=$!
./run_rear.sh after default after_default2 > logs/after_default2.run.log 2>&1
touch $PWD/logs/after_default2_cpu.txt.stop; sleep 12; kill $S 2>/dev/null
