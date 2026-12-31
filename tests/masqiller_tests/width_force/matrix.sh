#!/bin/bash
cd $(dirname $(realpath $0))
for a in "0.5 false" "15 true" "15 false" "40 false" "80 false" "default false"; do
  set -- $a; echo "=== limit $1 assist $2  $(date +%T)"; ./run.sh $1 $2 > out_$1_$2.txt 2>&1; grep -v sim_gate out_$1_$2.txt
done
echo MATRIX_DONE
