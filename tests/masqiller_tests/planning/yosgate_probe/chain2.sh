#!/bin/bash
# A: gate replica (sensors + Nav2 goal 1) on yosemite_core without trunk collisions (no trunk within 8 m of the route;
#    removes the 7x physics cost so the drive window covers more sim time). C: same, grass/wetland/shrub visuals removed.
D=$HOME/swerve_metrics/masqiller_tests/planning/yosgate_probe
P="9.5 -6.5 4.23 1.309"
# wait until my previous probe has cleaned up (one sim at a time)
while kill -0 347709 2>/dev/null; do sleep 5; done
NAV=1 REST_WALL=40 DRIVE_WALL=600 $D/probe.sh A_gate $D/yosemite_core_notrunks.sdf yosemite_core $P > $D/logs/A_gate.txt 2>&1
NAV=1 REST_WALL=40 DRIVE_WALL=600 $D/probe.sh C_nograss $D/yosemite_core_nograss_notrunks.sdf yosemite_core $P > $D/logs/C_nograss.txt 2>&1
echo CHAIN2_DONE > $D/logs/chain2.done
