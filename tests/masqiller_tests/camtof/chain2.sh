#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/camtof
./run.sh obj_level obj.sdf obj_drive.py object_safety:=true
MASQILLER_CAMERA_LEVEL=false ./run.sh obj_low obj.sdf obj_drive.py object_safety:=true
echo CHAIN2 DONE
