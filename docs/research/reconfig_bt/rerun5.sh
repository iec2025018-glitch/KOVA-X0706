#!/bin/bash
# 11 Dec ~15:40: mix4 = only the two mix3 runs that were INVALID (reactive, fixed_home: the restarted motor model and
# every process started after the first run got no /clock / no /robot_description -> zero drive). Harness fixes:
# rig.restart_motor_model_healthy (fresh-state + URDF + /wheel_controller/motor readiness, 3 attempts, else INVALID),
# eval_mixed.py start-config / stack-heartbeat / no-drive INVALID checks, stale latched state cleared per run,
# RECONF_DOMAIN=64 (domain 111 put the DDS ports inside the Linux ephemeral range).
cd ~/swerve_metrics/research/reconfig_bt
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RECONF_DOMAIN=64
TAG=mix4 TEST_TIMEOUT=6000 OUT=$PWD/results/mixed4.csv RUNS=reactive:4,fixed_home:4 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages odom_tf:=false drop_sensors:=camera_rear,lidar,imu_,d435i_color" ./harness2.sh $PWD/worlds/reconfig_mixed.sdf reconfig_mixed 0 0 0.37 0 $PWD/eval_mixed.py > results/mix4.txt 2>&1
rc=$?; echo "$(date +%T) mix4 rc $rc"
echo RECONFIG_RERUN5_DONE
