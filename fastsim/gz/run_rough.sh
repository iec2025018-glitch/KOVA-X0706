#!/bin/bash
# One short Gazebo run for the lite rough-terrain check: Rubicon, standard spawn, motor model on, no sensors.
# Uses the shared sim gate; ROS_DOMAIN_ID 22, GZ_PARTITION fastsim_rough. harness_w.sh kills only its own
# process groups / processes whose environ has this ROS_DOMAIN_ID.
cd ~/swerve_metrics/masqiller_tests || exit 1
~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export DOM=22 PART=fastsim_rough SENSORS=false TAG=fastsim_rough LAUNCH_EXTRA="motor_model:=true"
timeout 900 ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 \
  $HOME/swerve_metrics/fastsim/gz/rough_traj.py > $HOME/swerve_metrics/fastsim/gz_logs/run_rough.txt 2>&1
echo "ROUGH_DONE rc=$?" >> $HOME/swerve_metrics/fastsim/gz_logs/run_rough.txt
