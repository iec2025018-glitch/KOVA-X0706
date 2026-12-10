#!/bin/bash
# Coordinator (11 Dec): run the dashboard sim check after the safety test harness (PID in WAIT_PID) exits.
cd $HOME/swerve_metrics/masqiller_tests/safety
while kill -0 ${WAIT_PID:-0} 2>/dev/null; do sleep 30; done
./safety_sim.sh dash -0.6 0 0.15 3.14159 "motor_model:=true safety:=true stability_guard:=true" dashboard_check.py
echo DASH_DONE rc=$?
