#!/bin/bash
# Overnight training with the robot's 28 deg tilt limit. Usage: ./train_tilt28.sh [name] [hours] [seed]   (add RESUME=1 to continue)
# Waits for the charger, keeps the laptop from sleeping while it runs, and trains in work_kit (the original kit stays untouched).
D="$(cd "$(dirname "$0")" && pwd)"; K="$D/work_kit"; NAME="${1:-mt_tilt28}"; H="${2:-8}"; SEED="${3:-1}"
case "$NAME" in mt|mt_fixtip|gpu) echo "refusing to overwrite a delivered policy"; exit 1;; esac
if [ -e "$K/rl_runs/$NAME/latest.pt" ] && [ "$RESUME" != 1 ]; then echo "$NAME already has a checkpoint: use RESUME=1 or a new name"; exit 1; fi
until grep -qs 1 /sys/class/power_supply/*/online; do echo "$(date +%T) on battery: waiting for the charger"; sleep 60; done
export MASQ_TILT_FAIL_DEG=28 MASQ_TILT_REDRAW=1 PY="$D/venv/bin/python" PROCS="${PROCS:-8}" OPENBLAS_NUM_THREADS=1
cd "$K" && exec systemd-inhibit --what=sleep:idle:handle-lid-switch --who=masqiller --why="RL training" ./run.sh train "$NAME" "$H" "$SEED" $([ "$RESUME" = 1 ] && echo --resume)
