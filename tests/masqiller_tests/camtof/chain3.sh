#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/camtof
MASQILLER_CAMERA_LEVEL=false ./run.sh obj_low2 obj.sdf obj_drive.py object_safety:=true
echo CHAIN3 DONE
