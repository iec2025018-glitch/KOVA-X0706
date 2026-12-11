#!/bin/bash
# 11 Dec re-run after the side-placement fix in lb_drive_test.py (see its docstring):
#  - the 5 runs lost when the first drive run hit TEST_TIMEOUT 7200 (chain.log "drive rc 124"):
#    trac_flat|level, trac_flat|lb, trac_side15|off|level|lb
#  - side_15_narrow / side_20_narrow x off|level|lb (tipped at rest: level-drop placement + modules left at +-90 deg)
# 11 runs at ~290 s each (first run: 25 in 7200 s); TEST_TIMEOUT 10800 leaves ~3x headroom. Results merge by key.
cd ~/swerve_metrics/research/load_balancing/sim
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
RUNS="side_15_narrow|off,side_15_narrow|level,side_15_narrow|lb,side_20_narrow|off,side_20_narrow|level,side_20_narrow|lb,trac_flat|level,trac_flat|lb,trac_side15|off,trac_side15|level,trac_side15|lb" \
TAG=drive2 TEST_TIMEOUT=10800 LAUNCH_EXTRA="motor_model:=true" OUT=$PWD/drive_results.json \
  ./lb_harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.15 0 $PWD/lb_drive_test.py > run_drive2.txt 2>&1
rc=$?; echo "$(date +%T) drive2 rc $rc" >> chain.log
echo CHAIN3_DONE >> chain.log
