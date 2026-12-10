#!/bin/bash
# prof_batch.sh <listfile> : runs every line "<tag> <world.sdf|path> <world_name> <x> <y> <z> <yaw> <test.py> [VAR=value ...]"
# inside ONE exclusive sim_gate hold (RTF/timing numbers need the machine alone); results/<tag>.txt, summary to stdout.
P=$HOME/swerve_metrics/masqiller_tests; R=$P/rtf_opt; cd $R
LIST=$1; HOLD=${HOLD:-3600}
# EXCL=0: no exclusive hold, the normal gate before every launch (accuracy runs, not timing)
if [ "${EXCL:-1}" = 1 ]; then
  SIM_GATE_HOLD=$HOLD SIM_GATE_PIDFILE=$R/gate_$$.pid $P/sim_gate.sh 7500 1 || exit 1
  echo "$(date +%T) hold taken (load $(cut -d' ' -f1 /proc/loadavg))"
fi
while read -r tag sdf wn x y z yaw py rest; do
  [ -z "$tag" ] || [ "${tag:0:1}" = "#" ] && continue
  [ "${sdf:0:1}" = "/" ] || sdf=$R/worlds/$sdf
  [ "${EXCL:-1}" = 1 ] || $P/sim_gate.sh 7500 < /dev/null || exit 1
  echo "$(date +%T) start $tag"
  env TAG=$tag CASE=$tag $rest timeout ${TMO:-600} ./harness_rtf.sh $sdf $wn $x $y $z $yaw $py > results/$tag.txt 2>&1 < /dev/null
  echo "$(date +%T) $tag: $(grep -E '^(rest|straight|arc|slalom|flat|step_|low_mu|[0-9]+ )' results/$tag.txt | cut -c1-120 | tr '\n' '|' ) load $(cut -d' ' -f1 /proc/loadavg)"
done < $LIST
[ -f $R/gate_$$.pid ] && { kill $(cat $R/gate_$$.pid) 2>/dev/null; rm -f $R/gate_$$.pid; echo "$(date +%T) hold released"; }
echo "$(date +%T) BATCH_DONE $LIST"
