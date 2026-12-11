#!/bin/bash
# offline only: timing check (new code) + timing-off matrices vs the 03:23 baselines
D=~/swerve_metrics/masqiller_tests/slip; O=$D/results/timing; cd $D
MODE=${1:-new}
PRM=${PARAMS:-{\}}
TAG=${TAG:-$MODE}
case $MODE in
 new)  ARGS="";;
 before) ARGS="--nostamp";;
 new_*) ARGS="";;
 *) ARGS="--keep $MODE";;
esac
for s in v330 v330L v06; do nice -n 5 python3 timing_check.py $ARGS --params "$PRM" --only $s --json $O/tc_${s}_$TAG.json > $O/tc_${s}_$TAG.txt 2>&1 & done
if [ "$TAG" = new ]; then
 nice -n 5 python3 analyze.py --matrix 330 data/v330.jsonl data/v330s.jsonl --json $O/m_v330.json > $O/m_v330.txt 2>&1 &
 nice -n 5 python3 analyze.py --matrix 330 data/v330L.jsonl --json $O/m_v330L.json > $O/m_v330L.txt 2>&1 &
 nice -n 5 python3 analyze.py --matrix 330e6 data/v06.jsonl --json $O/m_v06.json > $O/m_v06.txt 2>&1 &
fi
wait
if [ "$TAG" = new ]; then for m in v330 v330L v06; do python3 $O/cmp_matrix.py $O/m_$m.json $D/results/matrix_$m.json; cmp -s $O/m_$m.txt $D/results/matrix_$m.txt && echo "$m txt identical" || echo "$m txt DIFFERENT"; done; fi
echo "== $TAG done"
