#!/bin/bash
# rs_remote.sh <tag> <world> <mem> <timeout_s> [VAR=val ...]: run rs_run.sh on laptop 2 (WSL) via ~/remote_sim/run_remote.sh.
# Results land in place (runs/<tag>/); the main-laptop code version at submit time -> runs/<tag>/version_submit.json
# (WSL has no ~/KOVA-X0706 checkout, so the in-run stamp has no commit). Waits for ~/remote_sim/READY.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
tag=$1 world=$2 mem=$3 tmo=$4; shift 4
until [ -e ~/remote_sim/READY ]; do sleep 30; done
v=$(~/swerve_metrics/masqiller_tests/version_stamp.sh)
~/remote_sim/run_remote.sh --inplace --fetch $RS/runs/$tag --mem $mem --timeout $tmo --id rs_$tag -- \
  "env $(printf '%q ' "$@")bash $RS/rs_run.sh $tag $world"
rc=$?
mkdir -p runs/$tag; echo "$v" > runs/$tag/version_submit.json
[ -f runs/$tag/mon.csv ] && python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1
echo "$(date +%T) $tag rc=$rc $(tail -1 runs/$tag.analyze.txt 2>/dev/null)" >> runs/remote_done.txt
exit $rc
