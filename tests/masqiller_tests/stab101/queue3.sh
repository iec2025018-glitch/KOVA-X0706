#!/bin/bash
# after queue2.sh (fault study + default slope): guard dynamic-limits sim check
while kill -0 457202 2>/dev/null; do sleep 20; done
$HOME/swerve_metrics/masqiller_tests/stab101/run_dyn.sh
echo QUEUE3_DONE
