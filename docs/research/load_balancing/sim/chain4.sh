#!/bin/bash
# 11 Dec chain4 (harness3 fixes in lb_drive_test.py): re-run only the affected drive2 rows
#  - side_15_narrow|lb, side_20_narrow|off: placed:false from a stale pose read
#  - side_20_narrow|level, side_20_narrow|lb: placed:false from the 5 deg tolerance vs the 5.3 deg spring lean
#  - trac_side15|lb: leveller never actuated (no sign of life); now health-checked / restarted / marked invalid
# LB_DOMAIN=65 (108 is inside the Linux ephemeral port range). Results merge by key into drive_results.json
# (pre-run copy: masqiller_tests/results/drive_results.json.pre_harness3).
cd ~/swerve_metrics/research/load_balancing/sim
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST LB_DOMAIN=65
RUNS="side_15_narrow|lb,side_20_narrow|off,side_20_narrow|level,side_20_narrow|lb,trac_side15|lb" \
TAG=drive4 TEST_TIMEOUT=7200 LAUNCH_EXTRA="motor_model:=true" OUT=$PWD/drive_results.json \
  ./lb_harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.15 0 $PWD/lb_drive_test.py > run_drive4.txt 2>&1
rc=$?; echo "$(date +%T) drive4 rc $rc" >> chain.log
echo CHAIN4_DONE >> chain.log
