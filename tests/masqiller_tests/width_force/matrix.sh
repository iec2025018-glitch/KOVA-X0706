#!/bin/bash
cd $(dirname $(realpath $0))
for a in "0.5 false" "15 false" "15 false feedback" "15 true" "40 false" "default false" "80 false"; do
  set -- $a; T=$(echo $a | tr ' ' '_'); echo "=== $a  $(date +%T)"; ./run.sh $a > out_$T.txt 2>&1; grep -v sim_gate out_$T.txt | tail -n 12
done
echo MATRIX_DONE
