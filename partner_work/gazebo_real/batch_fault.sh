#!/bin/bash
# Jammed wheel with the motor and battery limits: 3 slopes x normal/auto x robots SEEDS (default 0-3), PAR at a time. Finished ones are skipped.
D="$(cd "$(dirname "$0")" && pwd)"; cd "$D"; export OUT="${OUT:-$D/runs_fault}"; mkdir -p "$OUT"
one() { t=fault; [ "$MOTOR" = 0 ] && t=${t}old; [ "$LOWGRIP" = 1 ] && t=${t}low; t=${t}_v20; [ -s "$OUT/${t}_$3_$4_$5_s$2.json" ] || timeout -k 2 240 ./run_fault.sh "$@" 2>/dev/null | grep '"mode"' | cut -c1-400; }; export -f one
for f in ${FAULTS:-jammed}; do for a in ${SLOPES:-8 14 0}; do for s in ${SEEDS:-0 1 2 3}; do for c in normal auto; do echo "fault $s $a $f $c"; done; done; done; done | xargs -P "${PAR:-2}" -L 1 bash -c 'one "$@"' _
