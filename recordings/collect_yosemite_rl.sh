#!/bin/bash
# Copy recorded Yosemite RL trial videos (rlbridge/runs/*/video.mp4) into recordings/yosemite_rl/ + an index of results.
RB=$HOME/swerve_metrics/masqiller_tests/rlbridge/runs; OUT=$HOME/swerve_metrics/recordings/yosemite_rl; IDX=$OUT/RUNS.md
{ echo "# Yosemite RL trial videos (auto-collected $(date '+%d %b %H:%M'))"; echo
  echo "Each row: run tag, controller/policy, section, result line from the trial's result.txt. 'fix' runs use the 05:45 success-rule fix (change_reasons/32); runs before it judged RL on the wrong test."; echo
  echo "| Video | Policy | Section | Result | RL starts/ok/fail |"; echo "|---|---|---|---|---|"
  for d in $(ls -td $RB/*/ ); do t=$(basename $d); v=$d/video.mp4; [ -f $v ] || continue
    sz=$(stat -c %s $v); [ $sz -gt 45000000 ] && continue
    cp -p $v $OUT/$t.mp4
    r=$d/result.txt; pol=$(grep -o "npz [^,]*" $r | head -1 | sed 's#.*/##'); sec=$(grep -o "section [a-z]*" $r | head -1 | cut -d' ' -f2)
    res=$(grep -E "^PASS=" $r | head -1); rl=$(grep -E "^rl_skill:" $r | sed 's/rl_skill: //; s/|.*//' | head -1)
    echo "| [$t]($t.mp4) | ${pol:-?} | ${sec:-?} | ${res:-running} | ${rl:-} |"
  done; } > $IDX.tmp && mv $IDX.tmp $IDX
