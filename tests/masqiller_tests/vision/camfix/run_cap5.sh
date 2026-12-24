#!/bin/bash
# capture chain 5: live CPU re-check of the terrain node (one BLAS thread, 5 Hz) + VO node; starts after 23:36
# (coordinator: no new sims on the main laptop before ~23:35)
C=$HOME/swerve_metrics/masqiller_tests/vision/camfix
D=$HOME/swerve_metrics/masqiller_tests/planning/demo
while [ $(date +%H%M) -lt 2336 ]; do sleep 20; done
LIVE=1 SPEED=0.3 EXTRA_NODES="ros2 launch masqiller_perception terrain_perception.launch.py use_sim_time:=true|ros2 run masqiller_localization visual_odometry.py --ros-args -p use_sim_time:=true -p imu_topic:=/imu/data" \
  $C/camfix_harness.sh flaws4 $D/flaws_demo.sdf 0.0 0.0 0.12 0.0 "1.0,-1.2;5.0,-1.2;5.6,0.0;6.6,0.0"
