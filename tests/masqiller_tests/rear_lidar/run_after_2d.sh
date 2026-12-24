#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar
sleep 5
while pgrep -u $USER -f "^/bin/bash ./run_after_l2b.sh" > /dev/null; do sleep 10; done
./cpu_sample.sh $PWD/logs/cpu_2d_cpu.txt & S=$!
./run_rear.sh after none cpu_2d > logs/cpu_2d.run.log 2>&1
touch $PWD/logs/cpu_2d_cpu.txt.stop; sleep 12; kill $S 2>/dev/null
