#!/bin/bash
# tilt case pitch_lb: lost when the first tilt run hit TEST_TIMEOUT 7200 (9/10 cases saved; results merge by case).
while kill -0 9429 2>/dev/null; do sleep 30; done
cd ~/swerve_metrics/research/load_balancing/sim
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=tilt CASES=pitch_lb TEST_TIMEOUT=7200 OUT=$PWD/tilt_results.json ./lb_harness.sh $PWD/lb_tilt.sdf lb_tilt 0 0 0.66 0 $PWD/lb_tilt_test.py > run_tilt_pitchlb.txt 2>&1
echo "tilt pitch_lb rc $?" >> chain.log
echo CHAIN2_DONE >> chain.log
