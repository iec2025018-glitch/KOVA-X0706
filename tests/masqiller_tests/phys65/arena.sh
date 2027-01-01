#!/bin/bash
T=$HOME/swerve_metrics/masqiller_tests; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; cd $T/planning_arena
r() { tag=$1; kind=$2; shift 2; echo "$(date +%T) $tag"; env MASQ_PHYS_FIX=1 "$@" ./run65.sh $tag $kind; grep -h '^GOAL' results/c65/$tag.txt | cut -c1-330; tail -n 1 results/c65/$tag.txt | cut -c1-200; }
r gap_rear arena NARROW=1 SPAWN="12.5 0 0.25 0" GOALS="18.0,0.0;13.0,0.0" MASQ_GAP_DEPTH=true
r open_rear arena GOALS="7.5,0.0;12.0,0.0"
echo ARENA DONE
