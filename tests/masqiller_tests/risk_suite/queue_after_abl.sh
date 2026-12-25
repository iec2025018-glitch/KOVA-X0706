#!/bin/bash
# queue_after_abl.sh (25 Dec 18:55): reconf slot after queue_ablation.sh: F2c full freeze (camera + L2 lidar, change 37)
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
until grep -q "queue end" runs/ablation_done.txt 2>/dev/null; do sleep 20; done
AVAIL_MIN=5000 END_AT="+60 minutes" ./queue_freeze_full.sh
