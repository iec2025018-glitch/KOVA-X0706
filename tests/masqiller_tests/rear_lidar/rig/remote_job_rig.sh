#!/bin/bash
# laptop-2 job: final-mount rig F (URDF default inverted L2 + hanger, widths, with / without objects), then gz CPU of one
# robot without and with the L2 (10 Hz, subscribed).
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
./run_rig_any.sh rig_F.sdf rigF.npz 5 $(cat rig_F.topics) > rigF.out 2>&1
C="/camera/image /camera/rgbd/depth_image"
./run_cost_any.sh rig_E.sdf nolidar 30 $C > cost_nolidar.out 2>&1
./run_cost_any.sh rig_C.sdf l2_10hz 30 /lidar_solo/points $C > cost_l2_10hz.out 2>&1
