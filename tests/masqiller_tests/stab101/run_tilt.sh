#!/bin/bash
# Sim tilt-table check with electronics (2200 mAh): narrow track, roll right + pitch back (steered 90), lift 0 / 40 mm.
A=$HOME/swerve_metrics/masqiller_tests/a7; S=$HOME/swerve_metrics/masqiller_tests/stab101
export WIDTH=-0.12 CASES="roll_right,pitch_back" HEIGHTS="0.0,0.04" OUT=$S/tilt_elec.json RATE=0.3
export PRED=$(python3 -c "import json; print(json.dumps(json.load(open('$A/elec_update/tilt_pred.json'))['small']))")
cd $A
ROBOT_ENV="MASQILLER_ELECTRONICS=true" TAG=tilt SENSORS=false LAUNCH_EXTRA="cascade:=true rigid_suspension:=false" \
  HARNESS_TIMEOUT=2400 $S/harness.sh $A/world_narrow.sdf a7tilt 0 0 0.01 0 $A/tilt_test.py
