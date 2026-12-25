#!/bin/bash
# Y2b_meadow_lean_v9 live check (after codefix -> v8 -> v9 installs): the Y2b spawn args with camera_rear KEPT (5 Hz,
# 320x240) and the mapper's rear colour ON. Everything else as rec_y2b.sh (DOM 52, lean, sim_gate priority, recorders).
export XA_OVERRIDE="leveler:=false drop_sensors:=lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10,camera_rear:5 sensor_res:=camera_rear:320x240 max_wheel_speed:=19.0"
export STACK_LAUNCH=$HOME/swerve_metrics/masqiller_tests/risk_suite/stack_mapperparam.launch.py
export MAPPER_PARAMS='{"veg_rear_colour": true}'
exec $HOME/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b_v9.sh ${1:-Y2b_meadow_lean_v9}
