#!/bin/bash
# sim_gate.sh [MEM_MB] [MAX_SIMS]: shared launch gate for every sim harness (all agents and scripts).
# Blocks until this caller holds the machine-wide lock AND available memory >= MEM_MB AND fewer than MAX_SIMS
# gz-sim-main processes run (the user's GUI counts). On "go" the lock stays held 90 s by a detached sleep, so the
# next harness measures memory only after this sim has loaded. Launches are serialized; no stampede when memory frees.
# Use in a harness instead of a private memory loop:   ~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || exit 1
# EXCLUSIVE (for RTF / timing measurements, which are worthless on a shared CPU): MAX_SIMS=1 waits until no other
# sim runs (others queue behind the lock meanwhile) and SIM_GATE_PIDFILE=<file> keeps the lock until the caller
# kills the PID written there, i.e. for the whole run:
#   SIM_GATE_HOLD=3600 SIM_GATE_PIDFILE=/tmp/x.pid sim_gate.sh 7500 1 || exit 1; <run>; kill $(cat /tmp/x.pid)
NEED=${1:-7500}; MAX=${2:-4}; LOCK=$HOME/swerve_metrics/.sim_gate.lock; HOLD=${SIM_GATE_HOLD:-90}
exec 9>>"$LOCK"
flock 9
while :; do
  MEM=$(free -m | awk '/^Mem:/{print $7}')
  N=$(ps -eo comm= | grep -c '^gz-sim-main$')
  [ "$MEM" -ge "$NEED" ] && [ "$N" -lt "$MAX" ] && break
  echo "$(date +%T) sim_gate: waiting (mem $MEM/$NEED MB, sims $N/$MAX)" >&2
  sleep 30
done
echo "$(date +%T) sim_gate: go (mem $MEM MB, sims running $N)" >&2
setsid sleep "$HOLD" 9>&9 < /dev/null > /dev/null 2>&1 &
[ -n "$SIM_GATE_PIDFILE" ] && echo $! > "$SIM_GATE_PIDFILE"
exit 0
