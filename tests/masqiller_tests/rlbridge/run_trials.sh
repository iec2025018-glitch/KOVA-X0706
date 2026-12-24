#!/bin/bash
# RL slope bridge trials in Gazebo (headless). usage: run_trials.sh <tag> [MODES] ; env ANGLES TRIALS
P=$HOME/swerve_metrics/masqiller_tests; cd $P/rlbridge
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DOM=56 PART=rlbridge SENSORS=true
export LAUNCH_EXTRA="motor_model:=true drop_sensors:=lidar,d435i,camera,tof"
export TAG=$1 MODES=${2:-rl,rl_map,bt}
$P/sim_gate.sh 5000 || exit 1
timeout 5400 $P/harness_w.sh $P/rlbridge/rl_slope.sdf rl_slope 0.0 0.0 0.15 0 $P/rlbridge/rl_slope_trials.py
echo "TRIALS_DONE rc=$?"
