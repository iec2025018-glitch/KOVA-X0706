#!/bin/bash
# RUN_AFTER helper: let the demo drive until the trace reaches leg ${LEGS:-2} (out and back) or ${VAL_TMO:-1500} s wall;
# also records RTF/CPU over the whole drive with bench.py (WARM 5, WIN = until done).
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; T=$W/demo/logs/reconf_trace.csv; end=$((SECONDS+${VAL_TMO:-1500}))
sleep 20
while [ $SECONDS -lt $end ]; do
  l=$(tail -1 $T 2>/dev/null | cut -d, -f2); [ -n "$l" ] && [ "$l" != leg ] && [ "$l" -ge ${LEGS:-2} ] && break; sleep 10; done
echo "val_wait: leg $(tail -1 $T | cut -d, -f2) after $SECONDS s"
