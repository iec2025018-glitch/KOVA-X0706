#!/bin/bash
# independent re-run of partner's Gazebo claims with new seeds; system gz bindings; one robot at a time
D=$(cd "$(dirname "$0")" && pwd); KIT=$HOME/KOVA-X0706
source /opt/ros/lyrical/setup.bash
export GZ_PARTITION=pv$$ GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p $D/gazebo/runs $D/gazebo/runs_fault_grip
c() { local lift=$1 kerb=$2 seed=$3 steps=$4 mode=$5 sp=12; [ $lift != 80 ] && sp=20
  LIFT_MM=$lift LIFT_SPEED=$sp timeout 1500 nice -n 10 python3 $D/gazebo/climb_gz.py $KIT $D/gazebo/runs $kerb $seed $steps "" 0 $mode 2>>$D/err.log | grep kerb_mm; }
for s in 101 102 103 104 105; do c 80 40 $s 1 climb; done
for s in 101 102 103; do c 80 40 $s 1 drive; done
for s in 101 102 103 104 105; do c 160 80 $s 1 climb; done
for s in 101 102 103; do c 80 40 $s 2 climb; done
for f in jammed none; do for a in 14 8 0; do for s in 0 1; do for k in normal auto; do
  timeout 600 nice -n 10 python3 $D/gazebo/fault_grip_gz.py $KIT $D/gazebo/runs_fault_grip fault $s $a $f $k 2>>$D/err.log | grep '"mode"'; done; done; done; done
echo VERIFY_DONE
