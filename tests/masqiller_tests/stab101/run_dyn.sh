#!/bin/bash
# guard dynamic-limits sim check (coordinator request), validation_courses C2 boards, domain 101 (21 after the pending harness.sh remap) via harness.sh/sim_gate
S=$HOME/swerve_metrics/masqiller_tests/stab101; SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
cd $S
TAG=dyn ROBOT_ENV="MASQILLER_ELECTRONICS=true" SENSORS=true \
  LAUNCH_EXTRA="motor_model:=true leveler:=true leveler_profile:=load_balance drop_sensors:=tof,d435i,lidar,camera_rear,imu_" \
  HARNESS_TIMEOUT=${TMO:-3600} $S/harness.sh $SH/worlds/validation/validation_courses.sdf validation_courses -5 0 0.15 0 $S/dyn_test.py > $S/run_dyn.txt 2>&1
echo "dyn rc $?"
