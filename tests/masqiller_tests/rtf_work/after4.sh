#!/bin/bash
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W
until grep -q VBATCH_DONE logs/vbatch3.log 2>/dev/null; do sleep 20; done
./vbatch.sh vlist_reps.txt > logs/vbatch_reps.log 2>&1
