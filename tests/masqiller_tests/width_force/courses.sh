#!/bin/bash
cd $(dirname $(realpath $0))
until grep -q MATRIX_DONE matrix.txt; do sleep 20; done
for a in "R_wf_15 15" "R_wf_default default" "R_wf_15_r2 15"; do
  set -- $a; echo "=== $a $(date +%T)"; ./course.sh $1 $2; grep -E 'VERDICT|monitor:|robot up' $1.out | cut -c1-400
done
echo COURSES_DONE
