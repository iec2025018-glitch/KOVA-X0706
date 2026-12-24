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
# PRIORITY lane (user-priority tests only): SIM_GATE_PRIORITY=1 skips the lock queue but still needs the memory and
# waits while an exclusive (timing) run is in progress, so it never spoils an RTF measurement.
# Edit-safe: the whole body is one function, so bash parses it completely before running; a caller already
# waiting inside the gate is not affected when this file is replaced. Always replace atomically (temp + mv).
# LIGHT worlds (11 Dec): measured footprint of a flat/validation sim is ~2.4 GB, a Yosemite sim ~4.3-6 GB. The 7500 MB
# request was sized for Yosemite, so light sims queued for hours. If no ancestor command line (up to 8 levels) names a
# heavy world (yosemite|rubicon|roboterrain|rt_|vision|SIM_GATE_HEAVY=1), NEED is capped at SIM_GATE_LIGHT_MB (5000).
# The 90 s hold still serialises launches, so memory is re-measured after each sim loads.
sim_gate_heavy() {
  [ "${SIM_GATE_HEAVY:-0}" = 1 ] && return 0
  local p=$PPID i a
  for i in 1 2 3 4 5 6 7 8; do
    [ -z "$p" ] || [ "$p" -le 1 ] && return 1
    a=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)
    echo "$a" | grep -qiE 'yosemite|rubicon|roboterrain|/rt_|vision' && return 0
    p=$(ps -o ppid= -p $p 2>/dev/null | tr -d ' ')
  done
  return 1
}
# HOLD (11 Dec, user-ordered priority): ~/swerve_metrics/.sim_gate.hold holds one extended regex per line (managed by
# sim_sched.sh). A caller whose ancestor command lines match any of them waits BEFORE taking the lock, so held groups
# never block the active one. Empty / missing file = no hold.
sim_gate_held() {
  local HF=$HOME/swerve_metrics/.sim_gate.hold re p i a
  [ -s "$HF" ] || return 1
  re=$(grep -vE '^(#|$)' "$HF" | paste -sd'|'); [ -n "$re" ] || return 1
  p=$PPID
  for i in 1 2 3 4 5 6 7 8; do
    [ -z "$p" ] || [ "$p" -le 1 ] && return 1
    a=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)
    echo "$a" | grep -qE "$re" && return 0
    p=$(ps -o ppid= -p $p 2>/dev/null | tr -d ' ')
  done
  return 1
}
sim_gate_main() {
  while sim_gate_held; do echo "$(date +%T) sim_gate: held by user priority order (sim_sched.sh)" >&2; sleep 30; done
  NEED=${1:-7500}; MAX=${2:-4}; LOCK=$HOME/swerve_metrics/.sim_gate.lock; HOLD=${SIM_GATE_HOLD:-90}
  # OOM CAP (24 Dec 23:10, after the 22:59 OOM freeze): ~/swerve_metrics/.sim_gate.max = machine-wide max sims
  # (applies to the priority lane too); every request also keeps SIM_GATE_RESERVE_MB (default 2500) free for the desktop.
  CAP=$(cat $HOME/swerve_metrics/.sim_gate.max 2>/dev/null | tr -dc 0-9); [ -n "$CAP" ] && [ "$MAX" -gt "$CAP" ] && MAX=$CAP
  if ! sim_gate_heavy; then LIGHT=${SIM_GATE_LIGHT_MB:-5000}; [ "$NEED" -gt "$LIGHT" ] && NEED=$LIGHT; fi
  NEED=$((NEED + ${SIM_GATE_RESERVE_MB:-2500}))
  EXF=$HOME/swerve_metrics/.sim_gate.exclusive
  if [ "${SIM_GATE_PRIORITY:-0}" = 1 ]; then
    while :; do
      MEM=$(free -m | awk '/^Mem:/{print $7}'); X=$(cat "$EXF" 2>/dev/null)
      N=$(ps -eo comm= | grep -c '^gz-sim-main$')
      { [ -z "$X" ] || ! kill -0 "$X" 2>/dev/null; } && [ "$MEM" -ge "$NEED" ] && [ "$N" -lt "$MAX" ] && break
      echo "$(date +%T) sim_gate(priority): waiting (mem $MEM/$NEED MB, exclusive run ${X:-none})" >&2; sleep 15
    done
    echo "$(date +%T) sim_gate(priority): go (mem $MEM MB)" >&2; return 0
  fi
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
  [ "$MAX" = 1 ] && echo $! > "$EXF"     # mark an exclusive (timing) run for the priority lane
  return 0
}
sim_gate_main "$@"; exit $?
