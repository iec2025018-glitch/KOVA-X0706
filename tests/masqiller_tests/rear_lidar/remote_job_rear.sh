#!/bin/bash
# laptop-2 job: rear / side / forward test with the URDF defaults (inverted L2, default motor), then the same with the
# 2D lidar (L2 off) for the CPU / RTF comparison; per-process CPU sampled every 10 s.
cd $HOME/swerve_metrics/masqiller_tests/rear_lidar; mkdir -p logs
for spec in "default after_default2" "none cpu_2d"; do set -- $spec
  ./cpu_sample_any.sh $PWD/logs/${2}_cpu.txt & S=$!
  ./run_rear_any.sh after $1 $2 > logs/$2.run.log 2>&1
  touch logs/${2}_cpu.txt.stop; sleep 12; kill $S 2>/dev/null
done
