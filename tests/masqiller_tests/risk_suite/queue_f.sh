#!/bin/bash
# queue_f.sh: failure-injection + low-battery envelope runs on the FROZEN stack (21:14 snapshot), lean profile, one at a time.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
export PROFILE=lean FROZEN=$RS/frozen_pre T_WALL=2400 DOM=${DOM:-51}
X=camera_rear,lidar,imu_a,imu_b,imu_c,tof
run() { local tag=$1; shift; [ -n "${ONLY:-}" ] && [[ " $ONLY " != *" $tag "* ]] && return; env "$@" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1; }
run f4_wheel_dead T_SIM=200 SPAWN_EXTRA="fault_injection:=true" INJECT="50:fault=front_left:free"
run f2_cam_freeze T_SIM=200 SPAWN_EXTRA="timing:=realistic" INJECT="50:sigstop=timing_relay;80:sigcont=timing_relay"
./mkcfg.sh 0.30 cfg/motor_soc30.yaml
run g1_lowbatt30 T_SIM=200 SPAWN_EXTRA="motor_config:=$RS/cfg/motor_soc30.yaml"
run f5_cmd_delay T_SIM=200 SPAWN_EXTRA='timing:=realistic timing_overrides:={"link":{"latency_down":[0.15,0.25]}}'
run f3_imu_noise T_SIM=200 SPAWN_EXTRA="sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
run f1_cam_absent T_SIM=90 SPAWN_EXTRA="drop_sensors:=$X,d435i"
./mkcfg.sh 0.12 cfg/motor_soc12.yaml
run g2_lowbatt12 T_SIM=200 SPAWN_EXTRA="motor_config:=$RS/cfg/motor_soc12.yaml"
