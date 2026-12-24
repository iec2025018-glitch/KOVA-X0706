#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar/rig
./run_rig.sh rig_A.sdf rigA.npz 15 $(cat rig_A.topics) > rigA.out 2>&1
./run_rig.sh rig_B.sdf rigB.npz 15 $(cat rig_B.topics) > rigB.out 2>&1
