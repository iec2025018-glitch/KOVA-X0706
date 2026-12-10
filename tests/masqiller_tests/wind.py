"""Side-wind test: drag F = 0.5*rho*Cd*A*v^2 (rho 1.2, Cd 1.1, side area 0.14 m^2 -> 0.0924 v^2 N) pushed on base_footprint (base_link is merged into it by the URDF->SDF conversion; the first version hit nothing).
At rest: 10, 20, 30 m/s side wind, 6 s sim each: drift and tilt. Then driving forward 0.3 m/s with 20 m/s side wind."""
import json, math, os, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
W = os.environ['WORLD']
def gt():
    # retry: under load (RTF ~0.2, 3 sims) `gz model -p` sometimes returns no pose (its service request times out);
    # regress quick run 11 Dec 03:40 died here with IndexError
    for _ in range(6):
        try:
            out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
        except subprocess.TimeoutExpired:
            out = ''
        nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
        if len(nums) >= 2:
            break
        time.sleep(0.5)
    else:
        raise RuntimeError('gz model -p returned no pose 6 times')
    (x, y, z), (r, p, yw) = nums[-2], nums[-1]
    return dict(x=x, y=y, z=z, roll=r, pitch=p, yaw=yw)
def wind(F):
    subprocess.run(['gz', 'topic', '-t', f'/world/{W}/wrench/clear', '-m', 'gz.msgs.Entity', '-p', 'name: "masqiller::base_footprint" type: LINK'], timeout=10)
    if F:
        subprocess.run(['gz', 'topic', '-t', f'/world/{W}/wrench/persistent', '-m', 'gz.msgs.EntityWrench', '-p',
                        f'entity {{name: "masqiller::base_footprint" type: LINK}} wrench {{force {{y: {F}}}}}'], timeout=10)
rclpy.init(); n = Node('wind', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_keepalive import CmdKeepAlive
ka = CmdKeepAlive(pub)   # keeps /cmd_vel alive while gt() blocks
end = time.time() + 60
while n.count_subscribers('/cmd_vel') == 0 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def hold(sim_s, vx=0.0):
    ka.set(vx); t0 = now(); worst = 0.0; k = 0
    while now() - t0 < sim_s:
        rclpy.spin_once(n, timeout_sec=0.02); k += 1
        if k % 40 == 0:
            g = gt(); worst = max(worst, abs(math.degrees(g['roll'])))
    return worst
rep = {}
hold(2.0)
for v in (10, 20, 30):
    F = round(0.0924 * v * v, 1); a = gt(); wind(F); roll = hold(6.0); b = gt(); wind(0); hold(1.0)
    rep[f'rest_{v}ms'] = dict(force_N=F, drift_mm=round(1e3 * math.hypot(b['x'] - a['x'], b['y'] - a['y']), 1),
                             roll_deg=round(math.degrees(b['roll']), 2), max_roll_deg=round(roll, 2))
F = round(0.0924 * 400, 1); a = gt(); wind(F); hold(4.0, 0.3); b = gt(); wind(0)
c, s = math.cos(a['yaw']), math.sin(a['yaw']); dx, dy = b['x'] - a['x'], b['y'] - a['y']
rep['drive_0.3_wind_20ms'] = dict(force_N=F, forward_m=round(c * dx + s * dy, 3), side_drift_mm=round(1e3 * (-s * dx + c * dy), 1),
                                  heading_change_deg=round(math.degrees(b['yaw'] - a['yaw']), 2))
print('REPORT ' + json.dumps(rep))
