#!/bin/bash
# sim_sched.sh — user-ordered sim priority (11 Dec 2026). Order (user): 1 SLAM + Nav2 (planning chain),
# 2 the other studies, 3 RQ2 / 3-wheel / penetration+rock / RTF / slope ladders, then RL (not started here).
# How: (a) ~/swerve_metrics/.sim_gate.hold lists the regexes of the groups not yet active; new sim_gate.sh callers
# whose ancestry matches wait before taking the lock. (b) Callers already waiting inside an older sim_gate version are
# paused by SIGSTOP on their blocked `flock` child (nothing is killed; SIGCONT on release). A caller that already holds
# the lock is never stopped (that would jam the queue). (c) A group is finished when no bash process of its chains
# exists; then the next group is released. Log: logs/sim_sched.log. Stop: kill this PID; then run with RESUME_ALL=1.
G=( 'queue_prio\.sh'
    'queue_elev2\.sh|chain_ramp\.sh|chain_timing\.sh|harness\.sh (full|off) |/loc/|loc_arena|soil_harness|soil_campaign|lb_harness|load_balancing|run_robot\.sh|enc_test\.py|steer_encoders|reconfig_bt|harness2\.sh|rungate\.sh|run_rough\.sh|fastsim|safety_sim\.sh|chain_safety\.sh|run_regress'
    'rq2_harness|run_matrix2?\.sh|rq2_pilot|chain_rq2\.sh|stab101|queue_all\.sh|fault_tolerant_3wheel|yos_queue2?\.sh|harness_yos|prof_batch\.sh|chain_rtf\.sh|rtf_opt|chain_slopes\.sh|slope_keepalive\.sh|slope_gff\.sh|spin_gate\.sh|run_all_gz\.sh|run_motor_slope|run_susp_grip|sysid/sim' )
NAME=( "SLAM+Nav2" "other studies" "RQ2/3-wheel/penetration/RTF/slopes" )
HF=$HOME/swerve_metrics/.sim_gate.hold; ST=$HOME/swerve_metrics/.sim_sched.stopped; touch $ST
log() { echo "$(date +%T) $*"; }
group_of() {   # ancestry of PID $1 -> group index (first match in group order) or -1
  local p=$1 i a k
  for i in 1 2 3 4 5 6 7 8 9; do
    p=$(ps -o ppid= -p $p 2>/dev/null | tr -d ' '); [ -z "$p" ] || [ "$p" -le 1 ] && break
    a=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)
    case "$a" in *snapshot-bash*) break;; esac
    for k in 0 1 2; do echo "$a" | grep -qE "${G[$k]}" && { echo $k; return; }; done
  done
  echo -1
}
alive() {      # any bash process running a chain of group $1 (not monitors / tails / greps)
  ps -eo pid=,args= | awk '$2 ~ /(^|\/)bash$/' | grep -v "sim_sched.sh" | grep -qE "${G[$1]}"
}
resume_all() { while read -r f; do kill -CONT $f 2>/dev/null && log "resumed flock $f"; done < $ST; : > $ST; }
if [ "${RESUME_ALL:-0}" = 1 ]; then resume_all; : > $HF; log "all resumed, hold cleared"; exit 0; fi
A=${START_GROUP:-0}; M=$A
write_hold() { { echo "# managed by sim_sched.sh: active group $A (${NAME[$A]}), backfill up to group $M"; for k in 0 1 2; do [ $k -gt $M ] && echo "${G[$k]}"; done; } > $HF.tmp; mv $HF.tmp $HF; }
T0=$(date +%s); SEEN=
write_hold; log "start: active group $A (${NAME[$A]})"
while :; do
  # every sim_gate.sh process is a caller still waiting (it exits at "go"); classify them
  declare -A WG=(); WL=""
  for W in $(ps -eo pid=,args= | awk '$2=="/bin/bash" && $3 ~ /sim_gate\.sh$/ {print $1}'); do
    g=$(group_of $W); WL="$WL $W:$g"; [ "$g" -ge 0 ] && WG[$g]=1
  done
  # priority with backfill (user, 11 Dec: "keep running other things in parallel"): the first group from A on that
  # has a waiter gets the turn; groups after it are held. With no waiter in A (its sim already running), A+1 fills in.
  M=2; for k in $(seq $A 2); do [ -n "${WG[$k]}" ] && { M=$k; break; }; done
  [ "$M" != "$PM" ] && { write_hold; log "turn: group $M (${NAME[$M]}) [active $A]"; PM=$M; }
  for e in $WL; do
    W=${e%%:*}; g=${e##*:}
    F=$(ps --ppid $W -o pid=,comm= | awk '$2=="flock"{print $1}'); [ -n "$F" ] || continue   # lock holder / hold loop
    st=$(ps -o stat= -p $F | cut -c1)
    if [ "$g" -gt "$M" ] && [ "$st" != T ]; then kill -STOP $F && echo $F >> $ST && log "paused waiter $W (group $g)"
    elif [ "$g" -le "$M" ] && [ "$st" = T ]; then kill -CONT $F; sed -i "/^$F\$/d" $ST; log "resumed waiter $W (group $g)"; fi
  done
  # bug fix 04:36: a group counts as finished only after it was seen alive (or 180 s passed with nothing of it),
  # so a scheduler started before its chains does not skip the group
  if alive $A; then SEEN=1; elif [ -z "$SEEN" ] && [ $(( $(date +%s) - T0 )) -lt 180 ]; then :; else
    log "group $A (${NAME[$A]}) finished"; A=$((A + 1)); PM=; SEEN=; T0=$(date +%s)
    if [ $A -gt 2 ]; then resume_all; : > $HF; log "ALL_GROUPS_DONE: ready for RL (Stage G)"; exit 0; fi
    log "active group now $A (${NAME[$A]})"
  fi
  unset WG; sleep 20
done
