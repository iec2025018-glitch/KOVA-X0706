#!/bin/bash
N=$HOME/swerve_metrics/masqiller_tests/night25; T=$HOME/swerve_metrics/masqiller_tests; cd $N
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd
for p in gpu:$HOME/rl_runs/gpu/best_policy.npz mt:$HOME/swerve_metrics/rl_runs/mt/best_policy.npz; do tag=stuck_${p%%:*}
  $T/sim_gate.sh 5000 2>>gate.log || continue
  env DOM=96 PART=n26_$tag WORLD=stuck_wheel TAG=$tag NPZ=${p#*:} LAUNCH_EXTRA="motor_model:=true drop_sensors:=lidar,d435i,camera,tof" SENSORS=true timeout 1500 $T/harness_yos.sh $T/stuck_wheel/worlds/stuck_wheel.sdf stuck_wheel -0.05 0 0.17 0 $N/rl_stuck.py > $tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^REPORT' $tag.log)"; done
echo QUEUE_DONE
