#!/bin/bash
# rec_start.sh <out.mp4>: start the true-speed recorder on the running demo. Stop: kill -INT $(cat logs/rec.pid)
cd $HOME/swerve_metrics/masqiller_tests/planning/demo; mkdir -p videos
export ROS_DOMAIN_ID=39 GZ_PARTITION=plandemo GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
P=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/config/dds/fastdds_large_data.xml; [ -f $P ] && export FASTDDS_DEFAULT_PROFILES_FILE=$P
echo $$ > logs/rec.pid; exec python3 rec_true.py "$1"
