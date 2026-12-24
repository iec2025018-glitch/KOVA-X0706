#!/bin/bash
# vbatch.sh <list>: lines "<tag> [VAR=value ...]" -> val_run.sh; then compare.py over all of them
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W; T=""
while read -r tag rest; do [ -z "$tag" ] || [ "${tag:0:1}" = "#" ] && continue
  ./val_run.sh $tag $rest > logs/$tag.out 2>&1 < /dev/null; T="$T logs/$tag"
  echo "$(date +%T) $tag [$rest]: $(grep '^rtf' results/$tag.txt) load $(cut -d' ' -f1 /proc/loadavg)"; done < $1
python3 compare.py $T; echo "VBATCH_DONE $1"
