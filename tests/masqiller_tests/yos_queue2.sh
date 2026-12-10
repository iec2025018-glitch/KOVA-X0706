#!/bin/bash
# Sequential sim queue (DOM 96, PART yospen_<tag>). Each line of yospen/queue.txt:
#   <tag> <script.py> <world.sdf> <world_name> <x> <y> <z> <yaw> [VAR=value ...]
# Lines are taken in order as they appear (append while running); results/yospen_<tag>.txt.
P=$HOME/swerve_metrics/masqiller_tests; cd $P; Q=$P/yospen/queue2.txt; touch $Q
i=0
while true; do
  line=$(sed -n "$((i+1))p" $Q)
  [ -z "$line" ] && { [ -f $P/yospen/queue2.stop ] && break; sleep 10; continue; }
  i=$((i+1)); set -- $line; tag=$1 py=$2 sdf=$3 wn=$4 x=$5 y=$6 z=$7 yaw=$8; shift 8
  # shared machine-wide launch gate; RTF-measuring runs (rtf_*, var_*) take the machine exclusively for the whole run
  case $tag in rtf_*|var_*) EXCL=1 ;; *) EXCL=0 ;; esac
  # consecutive exclusive runs share ONE exclusive hold (the machine is drained once, not per run)
  HP=$P/yospen/gate_excl.pid
  if [ $EXCL = 1 ]; then
    if ! { [ -f $HP ] && kill -0 $(cat $HP) 2>/dev/null; }; then
      SIM_GATE_HOLD=14400 SIM_GATE_PIDFILE=$HP $P/sim_gate.sh 7500 1 || exit 1
    fi
  else $P/sim_gate.sh 7500 || exit 1; fi
  echo "$(date +%T) start $tag (avail $(free -m | awk '/Mem:/{print $7}') MB)"
  env DOM=96 PART=yospen_$tag TAG=yospen_$tag CASE=$tag SENSORS=false "$@" timeout 1500 ./harness_yos.sh $sdf $wn $x $y $z $yaw $py > results/yospen_$tag.txt 2>&1
  echo "$(date +%T) $tag: $(grep -o 'REPORT.*' results/yospen_$tag.txt || tail -2 results/yospen_$tag.txt | tr '\n' ' ')"
  nxt=$(sed -n "$((i+1))p" $Q | awk '{print $1}')
  case $nxt in rtf_*|var_*) ;; *) [ $EXCL = 1 ] && kill $(cat $HP) 2>/dev/null ;; esac   # release unless the next run is exclusive too
done
echo QUEUE_DONE
