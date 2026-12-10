#!/bin/bash
# run.sh <narrow|mid|wide> <TAG> <CASES> [HEIGHTS]
cd ~/swerve_metrics/masqiller_tests/a7
W=$(python3 -c "print({'narrow':-0.12,'mid':0.0,'wide':0.108,'nw':-0.12,'wided':0.108,'rigid':-0.12}['$1'])")
export WIDTH=$W CASES="$3" HEIGHTS="${4:-0.0,0.04,0.08}" OUT=$PWD/sim_$2.json RATE=${RATE:-0.3}
export PRED=$(python3 - <<PY
import json; d=json.load(open('cog_analytic.json'))
out={}
for r in d['rows']:
    a=r['analytic']; h=r['ride_height']; w=r['width_offset']
    if abs(w-$W)>1e-6:
        out[f'roll_right@{h}@{w}']=a['roll_right']['sprung_edge_lip3mm' if w>-0.1 else 'sprung_edge']
        if '${RIGID:-false}'=='true': out[f'roll_right@{h}@{w}']=a['roll_right']['rigid_edge']
        continue
    out[f'roll_right@{h}']=a['roll_right']['sprung_edge_lip3mm' if $W>-0.1 else 'sprung_edge']
    out[f'pitch_fwd@{h}']=a['pitch_fwd']['sprung_edge_steer90']
    out[f'pitch_back@{h}']=a['pitch_back']['sprung_edge_steer90']
    out[f'pitch_fwd_steer0@{h}']=a['pitch_fwd']['sprung_edge']
    if '${RIGID:-false}'=='true':
        out[f'roll_right@{h}']=a['roll_right']['rigid_edge']; out[f'pitch_fwd@{h}']=a['pitch_fwd']['rigid_edge_steer90']
print(json.dumps(out))
PY
)
echo "PRED $PRED"
while [ $(free -m | awk '/Mem:/{print $7}') -lt 7500 ]; do echo "waiting for memory"; sleep 60; done
DOM=${DOM:-141} PART=${PART:-a141} TAG=a7_$2 SENSORS=false LAUNCH_EXTRA="cascade:=${CASCADE:-true} rigid_suspension:=${RIGID:-false}" \
  ../harness_w.sh $PWD/${WORLDFILE:-world_$1.sdf} a7tilt 0 0 0.01 0 $PWD/tilt_test.py
