#!/bin/bash
# capture chain 3 (after chain 2): maze loop around the boxes near the start (wall corners in view, 4 turns) for VO
C=$HOME/swerve_metrics/masqiller_tests/vision/camfix
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
while kill -0 157444 2>/dev/null; do sleep 10; done
SPEED=0.3 $C/camfix_harness.sh maze2 $SH/worlds/roboterrain/rt_maze.sdf -2.0 0.0 0.25 1.5708 "-2.0,2.5;-3.5,2.5;-3.5,-0.3;-2.2,-0.3;-2.2,1.0"
