#!/bin/bash
# SIL: fw_sil (firmware on a pty) + bringup sim:=false mock:=false (real hardware plugin) + sil_demo.py.
#   sil_run.sh OUTDIR [extra launch args]       (ROS_DOMAIN_ID defaults to 112)
# No Gazebo is started (the plant is inside fw_sil): ~0.6 GB. Stops only the processes it started (by PID/group).

OUT=${1:?outdir}; shift
mkdir -p "$OUT"
HERE=$(cd "$(dirname "$0")" && pwd)
FW=$HERE/../build/fw_sil
[ -x "$FW" ] || make -C "$HERE/.." fw_sil >/dev/null || exit 1
M=$(free -m | awk '/^Mem:/{print $7}'); [ "$M" -ge 2000 ] || { echo "only $M MB available"; exit 1; }
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-112} GZ_PARTITION=${GZ_PARTITION:-fw_sil}
UDP=${SIL_UDP:-47112}
LINK=$OUT/ttyMASQ
rm -f "$OUT/persist.bin"
"$FW" --link "$LINK" --persist "$OUT/persist.bin" --calibrated --udp $UDP --log "$OUT/fw_sil.csv" > "$OUT/fw_sil.out" 2>&1 &
FWP=$!
for i in $(seq 50); do [ -e "$LINK" ] && break; sleep 0.1; done
sed "s|^ports:.*|ports: $LINK|" ~/ros2_ws/src/masqiller_bringup/config/hardware.yaml > "$OUT/hardware_sil.yaml"
setsid ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=false sensors:=false \
  hardware_params:="$OUT/hardware_sil.yaml" "$@" > "$OUT/launch.log" 2>&1 &
L=$!
echo "fw_sil pid $FWP, launch pid $L"
sleep 10
timeout 400 python3 "$HERE/sil_demo.py" "$OUT/sil_results.json" $UDP 2>&1 | tee "$OUT/sil_demo.out"
if tr '\0' '\n' < /proc/$L/environ 2>/dev/null | grep -q "^ROS_DOMAIN_ID=$ROS_DOMAIN_ID\$"; then
  kill -INT -- -$L; sleep 5; kill -KILL -- -$L 2>/dev/null
fi
wait $L 2>/dev/null
kill -INT $FWP; wait $FWP
cat "$OUT/fw_sil.out"
