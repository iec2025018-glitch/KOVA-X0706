#!/bin/bash
# RUN_AFTER helper: let the demo drive until the trace reaches leg ${LEGS:-2} (out and back), or sim time
# ${VAL_SIM:-150} s (the stack stalls at the 560 mm passage 2 at x 20.6: the cap keeps runs comparable), or
# ${VAL_TMO:-1500} s wall.
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; T=$W/demo/logs/reconf_trace.csv; end=$((SECONDS+${VAL_TMO:-1500}))
sleep 20
while [ $SECONDS -lt $end ]; do
  r=$(tail -1 $T 2>/dev/null); l=$(cut -d, -f2 <<< "$r"); t=$(cut -d, -f1 <<< "$r")
  if [ -n "$l" ] && [ "$l" != leg ]; then
    [ "$l" -ge ${LEGS:-2} ] && break
    awk -v t="$t" -v m=${VAL_SIM:-150} 'BEGIN{exit !(t >= m)}' && break
  fi
  sleep 5; done
echo "val_wait: leg $(tail -1 $T | cut -d, -f2) sim t $(tail -1 $T | cut -d, -f1) after $SECONDS s"
