#!/bin/bash
# Final A1 rerun: one sim run per (skill, policy, MAP, lane). MAP=1 height map from the lidar, MAP=0 blind control.
# Motors as on 26 Dec (stepper lifts, 3:1 steering, motor model); lidar_post:=rear; depth camera dropped.
H=$(dirname $(readlink -f $0)); T=$HOME/swerve_metrics/masqiller_tests; cd $H/final
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd
EXTRA="motor_model:=true lift_motor:=stepper steer_gear:=3 drop_sensors:=camera_rear,tof,d435i lidar_post:=rear"
for job in ditch:gpu:1:D80 ditch:mt:1:D80 ditch:mt:1:D150 ditch:gpu:0:D80 ditch:gpu:0:D150 ditch:mt:0:D80 ditch:mt:0:D150 stuck:gpu:1:- stuck:mt:1:-; do
  IFS=: read -r k p MAP L <<< "$job"
  if [ $k = ditch ]; then W=ditch_cross; else W=stuck_wheel; fi
  if [ $p = gpu ]; then NPZ=$HOME/rl_runs/gpu/best_policy.npz; else NPZ=$HOME/swerve_metrics/rl_runs/mt/best_policy.npz; fi
  tag=${k}_${p}_map$MAP; [ $L != - ] && tag=${tag}_$L
  $T/sim_gate.sh 3500 2 2>>gate.log || continue
  env MAP=$MAP LANES=$L DOM=85 PART=audit_$tag WORLD=$W TAG=rlscan_$tag NPZ=$NPZ LAUNCH_EXTRA="$EXTRA" SENSORS=true \
    timeout 2400 $T/harness_yos.sh $H/worlds/$W.sdf $W -0.05 0 0.17 0 $H/rl_${k}_map.py > $tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^SCAN' $tag.log) $(grep -h '^REPORT' $tag.log)" >> done.txt
done
echo QUEUE_DONE >> done.txt
