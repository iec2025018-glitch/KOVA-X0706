#!/bin/bash
# sequential sims (same ROS domain, lb_harness default 108 -> 29 pending: never two at once)
cd ~/swerve_metrics/research/load_balancing/sim
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
TAG=tilt TEST_TIMEOUT=7200 OUT=$PWD/tilt_results.json ./lb_harness.sh $PWD/lb_tilt.sdf lb_tilt 0 0 0.66 0 $PWD/lb_tilt_test.py > run_tilt.txt 2>&1
echo "tilt rc $?" >> chain.log
TAG=drive TEST_TIMEOUT=7200 LAUNCH_EXTRA="motor_model:=true" OUT=$PWD/drive_results.json \
  CASES=side_15_narrow,side_20_narrow,side_15_mid,side_20_mid,up_5,up_10,pit,rocks,trac_flat,trac_side15 \
  ./lb_harness.sh $SH/worlds/validation/validation_courses.sdf validation_courses 0 0 0.15 0 $PWD/lb_drive_test.py > run_drive.txt 2>&1
echo "drive rc $?" >> chain.log
echo CHAIN_DONE >> chain.log
