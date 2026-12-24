#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
while pgrep -u $USER -f "^/bin/bash ./run_ab.sh" > /dev/null; do sleep 10; done
C="/camera/image /camera/rgbd/depth_image"
./run_cost.sh rig_E.sdf nolidar 30 $C
./run_cost.sh rig_C.sdf l2_10hz 30 /lidar_solo/points $C
./run_cost.sh rig_C5.sdf l2_5hz 30 /lidar_solo/points $C
./run_cost.sh rig_D.sdf rp2d 30 /scan $C
./run_rig.sh rig_F.sdf rigF.npz 5 $(cat rig_F.topics) > rigF.out 2>&1
