#!/bin/bash
cd /home/asus_kash/swerve_metrics/masqiller_tests/night25
./queue_jam.sh 999999999 > queue_jam.log 2>&1
./queue_probe.sh > queue_probe.log 2>&1
echo ALL_DONE >> queue_probe.log
