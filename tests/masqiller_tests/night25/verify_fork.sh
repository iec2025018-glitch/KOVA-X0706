#!/bin/bash
D=$HOME/swerve_metrics/masqiller_tests/night25
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=fk$$ GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p $D/kit_fork/runs
c() { LIFT_MM=$1 LIFT_SPEED=$2 timeout 1500 nice -n 10 python3 $D/partner/gazebo/climb_gz.py $D/kit_fork $D/kit_fork/runs $3 $4 1 "" 0 $5 2>>$D/kit_fork/err.log | grep kerb_mm; }
for s in 101 102 103 104 105; do c 80 12 40 $s climb; done
for s in 101 102 103; do c 160 20 80 $s climb; done
for h in 10 20; do c 80 12 $h 101 drive; done
echo FORK_DONE
