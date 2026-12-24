#!/bin/bash
# run_rig.sh WORLD.sdf OUT.npz SECONDS topic...   one headless static rig (domain 42 / rearlidar); also gz CPU per sim s
D=$HOME/swerve_metrics/masqiller_tests/rear_lidar/rig; cd $D
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} GZ_PARTITION=${GZ_PARTITION:-rearlidar} GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
W=$1; OUT=$2; SEC=$3; shift 3
[ -n "$REMOTE_SLOT" ] || $HOME/swerve_metrics/masqiller_tests/sim_gate.sh 3000 || exit 1
source /opt/ros/lyrical/setup.bash
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
EGLV=/usr/share/glvnd/egl_vendor.d/10_nvidia.json; [ -f $EGLV ] || { EGLV=; unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME; }
__EGL_VENDOR_LIBRARY_FILENAMES=$EGLV setsid nice -n 10 gz sim -r -s --headless-rendering $W > $OUT.gz.log 2>&1 < /dev/null &
G=$!
[ $# -gt 0 ] && nice -n 10 python3 $D/collect.py $OUT "$@"
sleep 2; WN=$(grep -o '<world name="[^"]*' $W | cut -d'"' -f2)
st() { gz topic -e -n 1 -t /world/$WN/stats 2>/dev/null | grep -A2 "^sim_time" | grep -E "sec|nsec" | head -2 | awk '{print $2}' | paste -sd' '; }
PID=$(pgrep -P $G -x gz-sim-main 2>/dev/null | head -1); [ -z "$PID" ] && PID=$(ps -eo pid=,comm= --ppid $G | awk '$2=="ruby"||$2=="gz-sim-main"{print $1}' | head -1)
cpu() { for p in $(ps -eo pid=,comm= | awk '$2=="gz-sim-main"{print $1}'); do e=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null); grep -qx GZ_PARTITION=$GZ_PARTITION <<< "$e" && awk '{print $14+$15}' /proc/$p/stat; done | head -1; }
s0=$(st); c0=$(cpu); w0=$(date +%s.%N); sleep $SEC; s1=$(st); c1=$(cpu); w1=$(date +%s.%N)
python3 -c "
s0=[float(x) for x in '$s0'.split()]; s1=[float(x) for x in '$s1'.split()]
ds=(s1[0]+s1[1]*1e-9)-(s0[0]+s0[1]*1e-9); dw=$w1-$w0; dc=($c1-$c0)/$(getconf CLK_TCK)
print(f'sim {ds:.1f} s in wall {dw:.1f} s: RTF {ds/dw:.3f}; gz-sim-main CPU {dc:.1f} s = {100*dc/dw:.0f} % of a core, {dc/max(ds,1e-6):.2f} cpu-s per sim-s')" | tee $OUT.cpu.txt
kill -INT $G 2>/dev/null; sleep 3
# not this script's ancestors (a queue script started with the same env would die too)
anc=" "; q=$$; while [ "$q" -gt 1 ] 2>/dev/null; do anc="$anc$q "; q=$(ps -o ppid= -p $q | tr -d ' '); done
for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac; e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue; grep -qx ROS_DOMAIN_ID=$ROS_DOMAIN_ID <<< "$e" && grep -qx GZ_PARTITION=$GZ_PARTITION <<< "$e" && kill -9 $p 2>/dev/null; done
echo done
