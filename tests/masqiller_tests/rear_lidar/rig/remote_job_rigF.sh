#!/bin/bash
# laptop-2 job: final-mount rig F only (URDF default inverted L2 + hanger, widths 0 / +0.108 / -0.12, with / without objects).
# Topics inline (run_remote.sh syncs only .py/.sh/.sdf/.yaml..., not .topics files).
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
./run_rig_any.sh rig_F.sdf rigF.npz 5 /lidar_finnarrown/points /lidar_finnarrow/points /lidar_finn/points /lidar_fin/points /lidar_finwiden/points /lidar_finwide/points  > rigF.out 2>&1
