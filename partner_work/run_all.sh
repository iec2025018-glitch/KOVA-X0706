#!/bin/bash
# Runs the extra experiments beside the training (about half the processor). Results: <folder>/results/
B="$(cd "$(dirname "$0")" && pwd)"; export HOME="$B/../dev_kit" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; PY="$B/../venv/bin/python"; K="$B/../dev_kit"
c() { "$PY" "$B/kerb_lift/climb_v3.py" "$K" "$B/kerb_lift/results" "$@"; }
case "$1" in
 a) c v3 60 60 555; c stairs 40 40 777;;
 b) c v3all 60 60 555;;
 grip) "$PY" "$B/bold_ideas/grip_sense.py" "$K" "$B/bold_ideas/results" 100;;
 repair) "$PY" "$B/bold_ideas/self_repair.py" "$K" "$B/bold_ideas/results" 60;;
 body) "$PY" "$B/body_design/design_search.py" "$K" "$B/body_design/results" 6 18 3;;
 climb) shift; c "$@";;
esac
