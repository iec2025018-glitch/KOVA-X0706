#!/bin/bash
# after the two rear runs: final-mount rig F, then gz CPU with / without the L2 (one robot). Started WITHOUT the domain env.
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
sleep 10
while pgrep -u $USER -f "^/bin/bash ./run_after_l2b.sh" > /dev/null || pgrep -u $USER -f "^/bin/bash ./run_after_2d.sh" > /dev/null; do sleep 10; done
./run_rig.sh rig_F.sdf rigF.npz 5 $(cat rig_F.topics) > rigF.out 2>&1
C="/camera/image /camera/rgbd/depth_image"
./run_cost.sh rig_E.sdf nolidar 30 $C > cost_nolidar.out 2>&1
./run_cost.sh rig_C.sdf l2_10hz 30 /lidar_solo/points $C > cost_l2_10hz.out 2>&1
