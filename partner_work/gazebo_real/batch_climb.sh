#!/bin/bash
# Realistic climbs (live camera + motor and battery): 40 mm with today's lifts, 80 mm with 160 mm lifts. PAR at a time, 5 to 8 minutes each. Finished ones are skipped.
D="$(cd "$(dirname "$0")" && pwd)"; cd "$D"; mkdir -p runs
one() { lift=$1 kerb=$2 seed=$3; t=""; sp=12; [ $lift != 80 ] && t="_lift$lift" && sp=20; [ -s "${OUT:-runs}"/gz_climb${t}_${kerb}x1_s${seed}.json ] && exit 0
  LIFT_MM=$lift LIFT_SPEED=$sp timeout -k 2 1500 ./run.sh $kerb $seed 1 "" 0 climb 2>/dev/null | grep kerb_mm; }; export -f one
{ [ -n "$LIST" ] && printf "%b\n" "$LIST" || for s in ${SEEDS:-1 2 3 4 5 6 7 8 9 10 11 12}; do echo "80 40 $s"; echo "160 80 $s"; done; } | xargs -P "${PAR:-2}" -L 1 bash -c 'one "$@"' _
