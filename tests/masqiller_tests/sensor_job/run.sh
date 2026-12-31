#!/bin/bash
# one audit drive: room + drop platform, sensors on, plus the opt-in vibration nodes
D=$HOME/swerve_metrics/masqiller_tests/sensor_job
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DOM=67 PART=sensjob TAG=sensjob SENSORS=true PYTHONPATH_AUDIT=$D
export MASQ_SENSOR_NOISE=off MASQILLER_IMU_ORIENTATION=truth
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh 5000 2 || exit 1
exec $HOME/swerve_metrics/masqiller_tests/harness_yos.sh $D/room_drop.sdf masqiller_test 0 0 0.02 0 $D/rec.py /home/asus_kash/swerve_metrics/sensor_audit_data/rec_20261231.pkl
