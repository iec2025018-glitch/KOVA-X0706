#!/bin/bash
# capture chain 4 (after chain 3): LIVE check of the new terrain node + new VO node in the flaws world
C=$HOME/swerve_metrics/masqiller_tests/vision/camfix
D=$HOME/swerve_metrics/masqiller_tests/planning/demo
while kill -0 196507 2>/dev/null; do sleep 10; done
LIVE=1 SPEED=0.3 EXTRA_NODES="ros2 launch masqiller_perception terrain_perception.launch.py use_sim_time:=true|ros2 run masqiller_localization visual_odometry.py --ros-args -p use_sim_time:=true -p imu_topic:=/imu/data" \
  $C/camfix_harness.sh flaws3 $D/flaws_demo.sdf 0.0 0.0 0.12 0.0 "1.3,-0.41;1.3,-1.2;4.5,-1.2;5.0,0.0;6.6,0.0"
