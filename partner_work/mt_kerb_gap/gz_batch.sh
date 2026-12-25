#!/bin/bash
# gz_batch.sh <first seed> <last seed> "<policy kerb drive shape>" ...   two at a time, seeds interleaved so arms stay balanced
cd "$(dirname "$0")"; a=$1; b=$2; shift 2
for s in $(seq $a $b); do for c in "$@"; do read -r p h d sh <<< "$c"; echo "$p $h $s $d $sh"; done; done | xargs -P 2 -L 1 timeout 600 ./gz_kerb.sh results_gz
echo BATCH DONE
