#!/bin/bash
# long drives + skills with the new defaults (datasheet noise, estimated IMU attitude). Training runs beside this.
T=$HOME/swerve_metrics/masqiller_tests; N=$T/night25; Q=$T/noise_runs; RS=$T/risk_suite
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SIM_GATE_RESERVE_MB=1000 SIM_GATE_LIGHT_MB=4000
echo 800 > /proc/self/oom_score_adj          # if memory runs out, the sims die first, not the training
log() { echo "$(date +%T) $*" >> $Q/done.txt; }
# skills (same settings as night25)
cd $Q
for p in gpu:$HOME/rl_runs/gpu/best_policy.npz mt:$HOME/swerve_metrics/rl_runs/mt/best_policy.npz; do
  for k in ditch:ditch_cross:ditch_cross:rl_ditch.py stuck:stuck_wheel:stuck_wheel:rl_stuck.py; do
    IFS=: read -r n w wn py <<< "$k"; tag=${n}_${p%%:*}; log "$tag start"
    $T/sim_gate.sh 4000 2>>gate.log || continue
    env MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd DOM=96 PART=noise_$tag WORLD=$w TAG=noise_$tag NPZ=${p#*:} SENSORS=true \
      LAUNCH_EXTRA="motor_model:=true drop_sensors:=lidar,d435i,camera,tof" timeout 2400 $T/harness_yos.sh $T/stuck_wheel/worlds/$w.sdf $wn -0.05 0 0.17 0 $N/$py > $tag.log 2>&1
    log "$tag $(grep -h '^REPORT' $tag.log)"
  done
done
# long drives (same settings as the 25 Dec change-40 runs)
cd $RS
drive() { name=$1; course=$2; shift 2; log "$name start"
  env STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' PROFILE=lean LEGS=2 T_WALL=2400 "$@" ./rs_run.sh $name $course > runs/$name.out 2>&1
  python3 rs_analyze.py runs/$name > runs/$name.analyze.txt 2>&1; log "$name $(tail -n 1 runs/$name.analyze.txt)"; }
drive R_reconf_noise reconf REMOTE_SLOT=yield ROS_DOMAIN_ID=51 GZ_PARTITION=rs_yield MEM_MIN=3000 T_SIM=200
drive Y2b_meadow_noise yosemite_meadow MEM_MIN=4500 T_SIM=320 DOM=52 MAPPER_PARAMS='{"veg_rear_colour": true}' \
  XA_OVERRIDE="leveler:=false drop_sensors:=lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10,camera_rear:5 sensor_res:=camera_rear:320x240 max_wheel_speed:=19.0"
drive Y11_noise yosemite_reconf MEM_MIN=4500 T_SIM=200 DOM=53 SDF=$T/rtf_work/worlds/yosemite_reconf_fast.sdf \
  XA_OVERRIDE="leveler:=false drop_sensors:=camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10 max_wheel_speed:=19.0"
log QUEUE_DONE
