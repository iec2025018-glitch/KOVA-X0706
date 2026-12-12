#!/bin/bash
# queue_drvA3.sh: phase-1 moves (physics_check.py: forward/reverse/sideways 0.30, diagonal, spin 0.80, sprint) on the flat
# test world, steer_hysteresis OFF then ON, after queue_drvA2.sh logged DRVA2_DONE. Domain 39 / plan2 only, one sim at a time.
T=$HOME/swerve_metrics/masqiller_tests; cd $T
log(){ echo "$(date +%T) $*"; }
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DOM=39 PART=plan2
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
log "waiting for DRVA2_DONE"
until grep -q DRVA2_DONE planning/logs/queue_drvA2.out 2>/dev/null; do sleep 60; done
for h in 0 1; do
  log "phys hyst=$h"
  MASQ_DRIVER_STEER_HYSTERESIS=$h TAG=phys_flat_drvA_h$h timeout 1800 ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py \
    > results/phys_flat_drvA_h$h.txt 2>&1
  log "phys hyst=$h rc $?"
done
log DRVA3_DONE
