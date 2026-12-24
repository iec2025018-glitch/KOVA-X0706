#!/bin/bash
# rs_startdemo.sh <tag> <reconf|yosemite_reconf> : exhibition-reliability start = the CURRENT planning/demo/start_demo.sh,
# transformed mechanically (sed) so it cannot touch the user's demo:
#   domain 39 / plandemo -> $DOM / test${DOM}_<tag>; logs -> runs/<tag>/logs; stop_demo.sh call removed (it would stop
#   the user's demo); demo_reconf.py / demo_panel.py / explain_window.py run from copies in the run dir (demo_reconf
#   writes logs/ next to itself); make_yosemite_reconf.py runs from a copy (it rewrites the world next to itself);
#   Qt windows offscreen (RViz, panel, explain); GUI=0 (no gz window); win.py (moves the user's X windows) skipped.
# Then: success = the robot drove >= 3 m along the lane within T_READY wall s of the start; hang = not.
# Records timings (world up, controllers, first move) and which demo processes are alive. Env: DOM, T_READY=900, PROFILE
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; D=$HOME/swerve_metrics/masqiller_tests/planning/demo
TAG=$1; WORLD=${2:-reconf}; DOM=${DOM:-54}; PART=test${DOM}_$TAG; H=$RS/runs/$TAG
case $DOM in 5[0-5]) ;; *) echo "DOM must be 50-55"; exit 2;; esac
rm -rf $H; mkdir -p $H/drv/logs $H/logs $H/yw
cp -p $D/demo_reconf.py $D/demo_panel.py $D/explain_window.py $H/drv/
cp -p $D/make_yosemite_reconf.py $H/yw/; ln -sf $D/yosemite_demo.sdf $H/yw/yosemite_demo.sdf
sed -e "s|^D=\$HOME/swerve_metrics/masqiller_tests/planning/demo; L=\$D/logs;|D=\$HOME/swerve_metrics/masqiller_tests/planning/demo; L=$H/logs;|" \
    -e "s|ROS_DOMAIN_ID=39 GZ_PARTITION=plandemo|ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART|" \
    -e "s|^\$D/stop_demo.sh|: stop_demo skipped|" \
    -e "s|\$D/demo_reconf.py|$H/drv/demo_reconf.py|g; s|\$D/demo_panel.py|$H/drv/demo_panel.py|g; s|\$D/explain_window.py|$H/drv/explain_window.py|g" \
    -e "s|python3 \$D/make_yosemite_reconf.py|python3 $H/yw/make_yosemite_reconf.py|g; s|SDF=\$D/yosemite_reconf.sdf|SDF=$H/yw/yosemite_reconf.sdf|" \
    -e "s|QT_QPA_PLATFORM=xcb|QT_QPA_PLATFORM=offscreen|g" \
    -e "s|python3 \$D/win.py place|: win.py skipped|" $D/start_demo.sh > $H/start_demo_test.sh
# the transform must have removed every reference to the user's demo domain / logs / stop script
for bad in 'ROS_DOMAIN_ID=39' 'plandemo' '^\$D/stop_demo.sh' 'L=\$D/logs' 'QT_QPA_PLATFORM=xcb' '\$D/demo_reconf.py'; do
  grep -qE "$bad" $H/start_demo_test.sh && { echo "transform incomplete: $bad still in start_demo_test.sh" | tee $H/result.txt; exit 3; }
done
chmod +x $H/start_demo_test.sh
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && echo $p; done; }
cleanup() { local K; K=$(ours); [ -n "$K" ] && kill -INT $K 2>/dev/null
  for i in $(seq 15); do sleep 1; [ -z "$(ours)" ] && break; done; K=$(ours); [ -n "$K" ] && kill -9 $K 2>/dev/null; }
trap 'cleanup; exit 130' INT TERM
[ $WORLD = yosemite_reconf ] && export SIM_GATE_HEAVY=1
T0=$(date +%s); echo "start $(date +%T) load $(cut -d' ' -f1 /proc/loadavg) mem_avail $(free -m | awk '/^Mem:/{print $7}')" > $H/result.txt
GUI=0 MEM_MIN=${MEM_MIN:-5000} setsid bash $H/start_demo_test.sh $WORLD > $H/start_demo.out 2>&1 < /dev/null &
SP=$!
# the start script blocks in sim_gate first; the ready clock starts when the gate says go
for i in $(seq 1440); do grep -q 'sim_gate: go\|sim_gate(priority): go' $H/start_demo.out 2>/dev/null && break; sleep 5; done
TG=$(date +%s); echo "gate go after $((TG-T0)) s" >> $H/result.txt
source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OK=0; X0=""
while [ $(( $(date +%s) - TG )) -lt ${T_READY:-900} ]; do
  sleep 15
  TR=$H/drv/logs/reconf_trace.csv
  if [ -s $TR ]; then
    read X0 XN <<< $(awk -F, 'NR==2{a=$3} END{print a, $3}' $TR)
    [ -n "$X0" ] && python3 -c "import sys; sys.exit(0 if abs(float('$XN')-float('$X0'))>=3 else 1)" 2>/dev/null && { OK=1; break; }
  fi
done
TE=$(date +%s)
{ echo "ready=$OK after $((TE-TG)) s from gate go"
  grep -E 'world up|robot up|all started' $H/start_demo.out
  echo "trace rows: $(($(wc -l < $H/drv/logs/reconf_trace.csv 2>/dev/null || echo 1)-1)), x start/now: ${X0:-?} / ${XN:-?}"
  echo "start script exit: $(kill -0 $SP 2>/dev/null && echo still-running || echo done)"
  for n in world clock spawn stack laps rviz panel explain; do
    f=$H/logs/$n.log; [ -f $f ] || continue
    echo "$n: lines $(wc -l < $f), tracebacks $(grep -c Traceback $f), died $(grep -cE 'process has died|exit code -' $f)"; done
  echo "alive: $(for p in $(ours); do tr '\0' ' ' < /proc/$p/cmdline | awk '{for(i=1;i<=NF;i++) if($i ~ /\.py$|gz$|rviz2$/){n=$i; sub(/.*\//,"",n); printf "%s ", n; break}}'; done)"
} >> $H/result.txt
cleanup; sleep 2; LO=$(ours); echo "leftover after cleanup: $(echo $LO | wc -w)" >> $H/result.txt
# stop-time red: tracebacks / non-zero exits that appeared during the SIGINT stop (shutdown-fix check)
for f in $H/logs/*.log; do t=$(grep -c Traceback $f); dd=$(grep -cE 'process has died' $f); [ $((t+dd)) -gt 0 ] && echo "after stop $(basename $f): tracebacks $t, died $dd ($(grep -oE '\[[a-z_]+\.py-[0-9]+\]: process has died' $f | tr '\n' ' '))"; done >> $H/result.txt
rm -rf $H/drv/logs/*.png $H/drv/__pycache__ $H/yw/yosemite_reconf.sdf
echo "RESULT $TAG ready=$OK" >> $H/result.txt; cat $H/result.txt
