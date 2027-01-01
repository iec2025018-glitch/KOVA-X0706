#!/bin/bash
# after the course runs: kerb drive-over (old vs fixed model), then narrow gap + Nav2 open goals with the fixes on. Domain 87.
P=$HOME/swerve_metrics/masqiller_tests/phys65; T=$HOME/swerve_metrics/masqiller_tests; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for i in $(seq 200); do grep -q 'QUEUE DONE' $P/queue2.log && break; sleep 10; done
cd $T/mech
for h in 10 20 25; do [ -f kerb$h.sdf ] || continue; for f in 0 1; do
  tag=kerb${h}_fix$f
  $T/sim_gate.sh 3500 2 >>$P/gate.log 2>&1 || { echo "$tag GATE_REFUSED"; continue; }
  env MASQ_PHYS_FIX=$f DOM=87 PART=phys87 TAG=phys_$tag SENSORS=false LAUNCH_EXTRA="sensors:=false motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc" timeout 900 $T/harness_yos.sh $T/mech/kerb$h.sdf masqiller_test 0 0 0.12 0 $T/mech/kerb.py > $P/$tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^REPORT' $P/$tag.log || echo NO_REPORT)"
done; done
# planning: a private copy of run55.sh on domain 87, with the fixes on
A=$T/planning_arena; mkdir -p $A/results/c65
sed -e 's/PART=plan73 PLAN_DOMAIN=73/PART=phys87 PLAN_DOMAIN=87/' -e 's|results/c55|results/c65|g' $A/run55.sh > $A/run65.sh; chmod +x $A/run65.sh; cd $A
r() { tag=$1; kind=$2; shift 2; echo "$(date +%T) $tag"; env MASQ_PHYS_FIX=1 "$@" ./run65.sh $tag $kind; grep -h '^GOAL' results/c65/$tag.txt | cut -c1-330; }
r gap_rear arena NARROW=1 SPAWN="12.5 0 0.25 0" GOALS="18.0,0.0;13.0,0.0" MASQ_GAP_DEPTH=true
r open_rear arena GOALS="7.5,0.0;12.0,0.0"
echo AFTER DONE
