#!/bin/bash
# RL ditch / stuck skills WITH the height map (MAP=1) and the blind control (MAP=0). Motors as in the 26 Dec runs
# (stepper lifts, 3:1 steering, motor model on) so only the map differs.
H=$(dirname $(readlink -f $0)); T=$HOME/swerve_metrics/masqiller_tests; cd $H
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd
EXTRA="motor_model:=true lift_motor:=stepper steer_gear:=3 drop_sensors:=camera_rear,tof,d435i lidar_post:=rear"
for job in ditch:gpu:1 ditch:mt:1 ditch:gpu:0 ditch:mt:0 stuck:gpu:1 stuck:mt:1; do
  IFS=: read -r k p MAP <<< "$job"
  if [ $k = ditch ]; then W=ditch_cross; else W=stuck_wheel; fi
  if [ $p = gpu ]; then NPZ=$HOME/rl_runs/gpu/best_policy.npz; else NPZ=$HOME/swerve_metrics/rl_runs/mt/best_policy.npz; fi
  tag=${k}_${p}_map$MAP
  $T/sim_gate.sh 3500 2 2>>gate.log || continue
  env MAP=$MAP DOM=85 PART=audit_$tag WORLD=$W TAG=rlscan_$tag NPZ=$NPZ LAUNCH_EXTRA="$EXTRA" SENSORS=true \
    timeout 2400 $T/harness_yos.sh $H/worlds/$W.sdf $W -0.05 0 0.17 0 $H/rl_${k}_map.py > $tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^SCAN' $tag.log) $(grep -h '^REPORT' $tag.log)" >> done.txt
done
echo QUEUE_DONE >> done.txt
