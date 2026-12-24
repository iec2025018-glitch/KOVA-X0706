#!/bin/bash
# after the rear test: rig B (no objects), CPU cost rigs, final-mount rig F. Started WITHOUT the domain env.
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
while pgrep -u $USER -f "^/bin/bash ./run_after_l2.sh" > /dev/null; do sleep 10; done
./run_rig.sh rig_B.sdf rigB.npz 5 $(cat rig_B.topics) > rigB.out 2>&1
./run_rig.sh rig_F.sdf rigF.npz 5 $(cat rig_F.topics) > rigF.out 2>&1
C="/camera/image /camera/rgbd/depth_image"
./run_cost.sh rig_E.sdf nolidar 30 $C > cost_nolidar.out 2>&1
./run_cost.sh rig_C.sdf l2_10hz 30 /lidar_solo/points $C > cost_l2_10hz.out 2>&1
./run_cost.sh rig_C5.sdf l2_5hz 30 /lidar_solo/points $C > cost_l2_5hz.out 2>&1
./run_cost.sh rig_D.sdf rp2d 30 /scan $C > cost_rp2d.out 2>&1
