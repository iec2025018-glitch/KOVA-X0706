#!/bin/bash
# queue_remote_f.sh: failure injection + envelope on the LIVE stack, laptop 2, one job at a time (one slot), lean profile.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
X=camera_rear,imu_a,imu_b,imu_c,tof
C="PROFILE=lean T_WALL=2700"
r() { local tag=$1 t=$2; shift 2; [ -n "${ONLY:-}" ] && [[ " $ONLY " != *" $tag "* ]] && return; ./rs_remote.sh $tag reconf 4300M 3300 $C T_SIM=$t "$@" > runs/$tag.out 2>&1; }
r g2_lowbatt12_live 240 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc12.yaml"
r f1_cam_absent_live 120 "SPAWN_EXTRA=drop_sensors:=$X,d435i"
r f2_cam_freeze_live 200 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
r f5_cmd_delay_live 200 'SPAWN_EXTRA=timing:=realistic timing_overrides:={"link":{"latency_down":[0.15,0.25]}}'
r f3_imu_noise_live 200 "SPAWN_EXTRA=sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
r g1_lowbatt30_live 200 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc30.yaml"
