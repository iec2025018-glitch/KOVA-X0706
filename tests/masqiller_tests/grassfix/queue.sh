#!/bin/bash
# queue.sh <wait_for_tag> then run.sh with the remaining args (env passes through). One grassfix sim at a time.
T=$HOME/swerve_metrics/masqiller_tests/grassfix; W=$1; shift
until grep -q "stopped" $T/logs/$W/run.log 2>/dev/null; do sleep 10; done
sleep 5
exec $T/run.sh "$@"
