#!/bin/bash
# batch.sh <listfile>: each line "<tag> <world> [VAR=value ...]" -> demo_bench.sh, one after another; summary lines
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W
while read -r tag world rest; do
  [ -z "$tag" ] || [ "${tag:0:1}" = "#" ] && continue
  env $rest ./demo_bench.sh $tag $world > logs/$tag.out 2>&1 < /dev/null
  echo "$(date +%T) $tag [$rest]: $(grep '^rtf' results/$tag.txt) load $(cut -d' ' -f1 /proc/loadavg)"
done < $1
echo "BATCH_DONE $1"
