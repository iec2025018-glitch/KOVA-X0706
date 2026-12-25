#!/bin/bash
# The main MuJoCo tests with new robots, split over PAR processes. Logs and rows: results/
D="$(cd "$(dirname "$0")" && pwd)"; cd "$D"; mkdir -p results
one() { LIFT_MM=$5 LIFT_SPEED=$6 ./run.sh $1 $2 $3 $4 "" $7 > results/log_$7_$1x$4_s$3.txt 2>&1; }; export -f one
{ for s in 4001 4002 4003 4004; do echo "40 25 $s 1 80 12 today"; echo "80 25 $s 1 160 20 lift160"; done; for s in 4005 4006; do echo "40 20 $s 2 80 12 today"; echo "100 20 $s 1 200 20 lift200"; done; echo "80 20 4007 2 160 20 lift160"; } | xargs -P "${PAR:-6}" -L 1 bash -c 'one $0 $1 $2 $3 $4 $5 $6'
