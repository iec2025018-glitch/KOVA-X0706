#!/bin/bash
# queue_yos_final.sh (25 Dec 18:55): Yosemite slot after the RL steps trial (steps_classmap_fixtip):
# 1) Y2b_meadow_v10: grass out-and-back with changes 35/36/38 live (rep2/mapfix: return-leg block at x 11.3)
# 2) Y11_final: combined cropped Yosemite course, same settings as Y10_speed_profile, everything installed.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
RB=$HOME/swerve_metrics/masqiller_tests/rlbridge
ST=runs/yos_final_done.txt; log() { echo "$(date +%T) $*" >> $ST; }
log "waiting for the RL trial"
until grep -q "^PASS=" $RB/runs/steps_classmap_fixtip/result.txt 2>/dev/null; do sleep 15; done; sleep 30
log "Y2b_meadow_v10 start"
XA_OVERRIDE="leveler:=false drop_sensors:=lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10,camera_rear:5 sensor_res:=camera_rear:320x240 max_wheel_speed:=19.0" \
STACK_LAUNCH=$RS/stack_mapperparam.launch.py MAPPER_PARAMS='{"veg_rear_colour": true}' DOM=52 PROFILE=lean MEM_MIN=5500 \
T_SIM=320 LEGS=2 timeout 2700 ./rs_run.sh Y2b_meadow_v10 yosemite_meadow > runs/Y2b_meadow_v10.out 2>&1
python3 rs_analyze.py runs/Y2b_meadow_v10 > runs/Y2b_meadow_v10.analyze.txt 2>&1
log "Y2b_meadow_v10 $(tail -n 1 runs/Y2b_meadow_v10.analyze.txt)"
log "Y11_final start"
XA_OVERRIDE="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0" \
SDF=$HOME/swerve_metrics/masqiller_tests/rtf_work/worlds/yosemite_reconf_fast.sdf DOM=53 PROFILE=lean MEM_MIN=5500 \
T_SIM=200 LEGS=2 timeout 2400 ./rs_run.sh Y11_final yosemite_reconf > runs/Y11_final.out 2>&1
python3 rs_analyze.py runs/Y11_final > runs/Y11_final.analyze.txt 2>&1
log "Y11_final $(tail -n 1 runs/Y11_final.analyze.txt)"
log "queue end"
