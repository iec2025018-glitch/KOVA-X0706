#!/bin/bash
# All Gazebo tests, 4 at a time (about 20 minutes). Finished ones are skipped. Results: runs/
D="$(cd "$(dirname "$0")" && pwd)"; cd "$D"; mkdir -p runs
one() { lift=$1 kerb=$2 seed=$3 steps=$4 mode=$5; t=""; [ $lift != 80 ] && t="_lift$lift"; [ -s runs/gz_${mode}${t}_${kerb}x${steps}_s${seed}.json ] && exit 0
  sp=12; [ $lift != 80 ] && sp=20; LIFT_MM=$lift LIFT_SPEED=$sp ./run.sh $kerb $seed $steps "" 0 $mode 2>/dev/null | grep kerb_mm; }
export -f one
{ for s in 1 2 3; do echo "160 80 $s 1 climb"; done; for s in 1 2 3 4 5; do echo "80 40 $s 1 drive"; done; for s in 1 2 3 4 5 6 7 8 9 10; do echo "80 40 $s 1 climb"; done; for s in 1 2 3 4; do echo "80 40 $s 2 climb"; done; for s in 4 5 6 7 8; do echo "160 80 $s 1 climb"; done; } | xargs -P "${PAR:-4}" -L 1 bash -c 'one $0 $1 $2 $3 $4'
