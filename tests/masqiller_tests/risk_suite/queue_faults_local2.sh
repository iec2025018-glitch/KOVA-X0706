#!/bin/bash
# queue_faults_local2.sh <g2 pid> <queue_local8 pid>: DOM-53 lane, continued. e1 starts only once the DOM-52 Yosemite v5 run has its
# stack up (or its chain is gone), so the soak never takes the memory the priority Yosemite run needs (sim_gate's priority lane
# skips the lock queue but does not hold back other lanes).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
X=camera_rear,imu_a,imu_b,imu_c,tof
r() { local tag=$1 t=$2; shift 2; env DOM=53 MEM_MIN=3000 PROFILE=lean T_WALL=${TW:-2700} T_SIM=$t "$@" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1; echo "$(date +%T) $tag $(tail -n 1 runs/$tag.analyze.txt)" >> runs/faults_local_done.txt; }
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 rs_analyze.py runs/g2_lowbatt12_live > runs/g2_lowbatt12_live.analyze.txt 2>&1; echo "$(date +%T) g2_lowbatt12_live $(tail -n 1 runs/g2_lowbatt12_live.analyze.txt)" >> runs/faults_local_done.txt
until grep -q "stack started" runs/Y2b_meadow_lean_v5/run.txt 2>/dev/null || ! kill -0 $2 2>/dev/null; do sleep 10; done
TW=6600 r e1_soak_live 1200 LEGS=0
r f1_cam_absent_live 120 "SPAWN_EXTRA=drop_sensors:=$X,d435i"
r f2_cam_freeze_live 200 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
r f5_cmd_delay_live 200 'SPAWN_EXTRA=timing:=realistic timing_overrides:={"link":{"latency_down":[0.15,0.25]}}'
r f3_imu_noise_live 200 "SPAWN_EXTRA=sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
r g1_lowbatt30_live 200 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc30.yaml"
