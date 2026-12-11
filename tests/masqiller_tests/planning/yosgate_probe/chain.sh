#!/bin/bash
# B/D/E: physics only (sensors off, no Nav2): stock / no trunk collisions / bullet collision detector.
# A: gate replica (sensors + Nav2 goal 1). C: gate replica on the no-grass variant. Each through sim_gate.sh.
D=$HOME/swerve_metrics/masqiller_tests/planning/yosgate_probe
SDF=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/yosemite_real/yosemite_core.sdf
P="9.5 -6.5 4.23 1.309"
SENSORS=false NAV=0 REST_WALL=40 DRIVE_WALL=60 $D/probe.sh B_phys $SDF yosemite_core $P > $D/logs/B_phys.txt 2>&1
SENSORS=false NAV=0 REST_WALL=40 DRIVE_WALL=60 $D/probe.sh D_notrunks $D/yosemite_core_notrunks.sdf yosemite_core $P > $D/logs/D_notrunks.txt 2>&1
SENSORS=false NAV=0 REST_WALL=40 DRIVE_WALL=60 $D/probe.sh E_bullet $D/yosemite_core_bullet.sdf yosemite_core $P > $D/logs/E_bullet.txt 2>&1
NAV=1 REST_WALL=40 DRIVE_WALL=900 $D/probe.sh A_gate $SDF yosemite_core $P > $D/logs/A_gate.txt 2>&1
NAV=1 REST_WALL=40 DRIVE_WALL=900 $D/probe.sh C_nograss $D/yosemite_core_nograss.sdf yosemite_core $P > $D/logs/C_nograss.txt 2>&1
echo CHAIN_DONE > $D/logs/chain.done
