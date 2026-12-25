#!/bin/bash
# Grip (16 robots) and broken wheel (3 slopes x none/jammed/dead x normal/auto x 4 robots, one per wheel) in Gazebo. PAR at a time. Finished ones are skipped.
D="$(cd "$(dirname "$0")" && pwd)"; cd "$D"; mkdir -p runs_fault_grip
one() { [ -s "runs_fault_grip/$1.json" ] && exit 0; shift; ./run_fault_grip.sh "$@" 2>/dev/null | grep '"mode"'; }; export -f one
{ for f in jammed dead none; do for a in 14 8 0; do for s in 0 1 2 3; do for c in normal auto; do echo "fault_${a}_${f}_${c}_s$s fault $s $a $f $c"; done; done; done; done; for s in $(seq 1 16); do echo "grip_s$s grip $s"; done; } | xargs -P "${PAR:-4}" -L 1 bash -c 'one "$0" "$@"'
