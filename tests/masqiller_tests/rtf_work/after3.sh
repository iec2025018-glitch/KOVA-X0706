#!/bin/bash
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W
until grep -q AFTER2_DONE logs/batch_abl.log 2>/dev/null; do sleep 20; done
./vbatch.sh vlist3.txt > logs/vbatch3.log 2>&1
python3 compare.py logs/v2_base logs/v2_both logs/v3_lean2ms >> logs/vbatch3.log
