#!/bin/bash
# kill only the sim queue (its own session, $1) if free memory gets low, so the RL training survives
while kill -0 $1 2>/dev/null; do
  [ $(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo) -lt 800 ] && { echo "$(date +%T) LOW MEMORY: stopping sim processes" >> done.txt
    for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$(cat $d/oom_score_adj 2>/dev/null)" = 800 ] && [ $p != $1 ] && [ $p != $$ ] && grep -qz '^GZ_PARTITION=' $d/environ 2>/dev/null && kill -9 $p 2>/dev/null; done; sleep 60; }
  sleep 5; done
