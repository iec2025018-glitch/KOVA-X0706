#!/bin/bash
# queue_last.sh (25 Dec 20:00): last hour. Yosemite slot (one Yosemite-size sim at a time):
#  1) Y2b_meadow_v12_rep2: repeat of the grass ALL PASS with change 40 on (n = 2)
#  2) Y11_ABL_reactive, 3) Y11_ABL_fixed: the ablation on a 2nd course (combined cropped Yosemite; anticipatory = Y11_final)
# Every run must end by 21:05 (wall caps); reports are written after.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
END=$(date -d "21:05" +%s); ST=runs/last_done.txt; log() { echo "$(date +%T) $*" >> $ST; }
left() { echo $((END - $(date +%s))); }
YW="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0"
SDFY=$HOME/swerve_metrics/masqiller_tests/rtf_work/worlds/yosemite_reconf_fast.sdf
if [ $(left) -gt 900 ]; then log "Y2b_meadow_v12_rep2 start"
  XA_OVERRIDE="leveler:=false drop_sensors:=lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10,camera_rear:5 sensor_res:=camera_rear:320x240 max_wheel_speed:=19.0" \
  STACK_LAUNCH=$RS/stack_yield.launch.py MAPPER_PARAMS='{"veg_rear_colour": true}' RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' \
  DOM=52 PROFILE=lean MEM_MIN=5500 T_SIM=320 LEGS=2 T_WALL=$(( $(left) - 120 )) ./rs_run.sh Y2b_meadow_v12_rep2 yosemite_meadow > runs/Y2b_meadow_v12_rep2.out 2>&1
  python3 rs_analyze.py runs/Y2b_meadow_v12_rep2 > runs/Y2b_meadow_v12_rep2.analyze.txt 2>&1
  log "Y2b_meadow_v12_rep2 $(tail -n 1 runs/Y2b_meadow_v12_rep2.analyze.txt)"; fi
for m in reactive fixed; do
  if [ $(left) -gt 600 ]; then log "Y11_ABL_$m start"
    XA_OVERRIDE="$YW" SDF=$SDFY STACK_LAUNCH=$RS/stack_mode.launch.py RECONF_MODE=$m DOM=53 PROFILE=lean MEM_MIN=5500 T_SIM=200 LEGS=2 \
      T_WALL=$(( $(left) - 120 )) ./rs_run.sh Y11_ABL_$m yosemite_reconf > runs/Y11_ABL_$m.out 2>&1
    python3 rs_analyze.py runs/Y11_ABL_$m > runs/Y11_ABL_$m.analyze.txt 2>&1
    log "Y11_ABL_$m $(tail -n 1 runs/Y11_ABL_$m.analyze.txt)"
  else log "Y11_ABL_$m SKIPPED (left $(left) s)"; fi
done
log "queue end"
