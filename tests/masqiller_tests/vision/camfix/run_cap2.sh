#!/bin/bash
# capture chain 2: maze first corridor + turn (VO), then flaws lane avoiding the passage walls (classifier)
C=$HOME/swerve_metrics/masqiller_tests/vision/camfix
D=$HOME/swerve_metrics/masqiller_tests/planning/demo
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
SPEED=0.3 $C/camfix_harness.sh maze1 $SH/worlds/roboterrain/rt_maze.sdf -2.0 0.0 0.25 1.5708 "-2.0,5.6;-4.0,5.9"
SPEED=0.3 $C/camfix_harness.sh flaws2 $D/flaws_demo.sdf 0.0 0.0 0.12 0.0 "1.0,0;1.0,-1.2;4.5,-1.2;5.0,0.0;6.6,0.0"
