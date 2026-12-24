#!/bin/bash
# queue_final.sh (25 Dec, last risk tests before the 07:10 deadline): f1, f2, f3, f5, BMS cutoff (3 % SoC), g1 (30 %),
# R11 + R12 repeat pair, then the soak until 07:05. One sim at a time, every run through sim_gate.sh (rs_run.sh).
# DOM 47 / partitions rs_final_<tag>: rs_run.sh's REMOTE_SLOT branch takes ROS_DOMAIN_ID + GZ_PARTITION from the env
# (no harness edit). Live src, lean, reconf. A run is skipped when it cannot finish by 07:05; T_WALL is capped so the
# monitor always stops in time.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
D=$HOME/swerve_metrics/masqiller_tests/planning/demo
END=$(date -d "07:05" +%s)
ST=runs/final_done.txt
DROP=$(awk -v k="  reconf)" 'index($0,k)==1{f=1;next} f&&/XA="/{print; exit}' $D/start_demo.sh | grep -o 'drop_sensors:=[^ "]*' | cut -d= -f2)
[ -n "$DROP" ] || DROP=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof
log() { echo "$(date +%T) $*" >> $ST; }
# r <tag> <T_SIM> <wall estimate s> [env...]
r() { local tag=$1 t=$2 need=$3; shift 3; local left=$((END - $(date +%s)))
  if [ $left -lt $need ]; then log "$tag SKIPPED (left ${left}s < need ${need}s)"; return 1; fi
  local tw=$((left - 300)); [ -n "${TW:-}" ] && [ $TW -lt $tw ] && tw=$TW
  log "$tag start T_SIM=$t T_WALL=$tw $*"
  env REMOTE_SLOT=final ROS_DOMAIN_ID=47 GZ_PARTITION=rs_final MEM_MIN=3000 PROFILE=lean T_SIM=$t T_WALL=$tw "$@" \
    ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1
  python3 p_eval.py runs/$tag > runs/$tag.peval.txt 2>&1
  log "$tag $(tail -n 1 runs/$tag.analyze.txt)"; }
log "queue start drop=$DROP"
TW=1500 r F1_cam_absent 150 600 "SPAWN_EXTRA=drop_sensors:=$DROP,d435i"
TW=1800 r F2_cam_freeze 200 700 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
TW=1800 r F3_noise_x2 200 700 "SPAWN_EXTRA=sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
TW=1800 r F5_cmd_delay 200 700 'SPAWN_EXTRA=timing:=realistic timing_overrides:={"link":{"latency_down":[0.15,0.25]}}'
TW=1800 r G3_bms_cut03 240 750 LEGS=4 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc03_final.yaml"
TW=1800 r G1_soc30 200 700 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc30_final.yaml"
TW=1500 r R11_rep_final 360 1000 LEGS=4
TW=1500 r R12_rep_final 360 1000 LEGS=4
[ -f runs/R11_rep_final/summary.json ] && [ -f runs/R12_rep_final/summary.json ] && \
  python3 rs_compare.py runs/R11_rep_final runs/R12_rep_final rep1112 > runs/compare_rep1112.txt 2>&1
unset TW; r E2_soak_final 1800 900 LEGS=0
log "queue end"
