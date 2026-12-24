#!/bin/bash
# queue_faults_local.sh: main laptop, 2nd sim lane (DOM 53, no priority): g2 low battery 12 % (incl. the slope climb), e1 soak
# 20 sim-min, then the other faults/envelope while time allows. Live stack, lean, GUI off. Runs beside the R4/R5/R6 + h chain (DOM 52/54).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
X=camera_rear,imu_a,imu_b,imu_c,tof
r() { local tag=$1 t=$2; shift 2; env DOM=53 MEM_MIN=3000 PROFILE=lean T_WALL=${TW:-2700} T_SIM=$t "$@" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1; echo "$(date +%T) $tag $(tail -n 1 runs/$tag.analyze.txt)" >> runs/faults_local_done.txt; }
r g2_lowbatt12_live 240 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc12.yaml"
TW=6600 r e1_soak_live 1200 LEGS=0
r f1_cam_absent_live 120 "SPAWN_EXTRA=drop_sensors:=$X,d435i"
r f2_cam_freeze_live 200 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
r f5_cmd_delay_live 200 'SPAWN_EXTRA=timing:=realistic timing_overrides:={"link":{"latency_down":[0.15,0.25]}}'
r f3_imu_noise_live 200 "SPAWN_EXTRA=sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
r g1_lowbatt30_live 200 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc30.yaml"
