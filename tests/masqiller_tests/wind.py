"""Side-wind test: drag F = 0.5*rho*Cd*A*v^2 (rho 1.2, Cd 1.1, side area 0.14 m^2 -> 0.0924 v^2 N) pushed on base_footprint (base_link is merged into it by the URDF->SDF conversion; the first version hit nothing).
At rest: 10, 20, 30 m/s side wind, 6 s sim each: drift and tilt. Then driving forward 0.3 m/s with 20 m/s side wind.
11 Dec windfix: the force goes through gz_wrench.LinkWrench (one gz-transport node that waits for the simulator's
ApplyLinkWrench subscriber, clear-then-set so exactly one persistent wrench is active) instead of one-shot
`gz topic -p` calls, whose single message can be lost before discovery (runs reported exactly 0 mm / 0.0 deg).
Poses come from the /world/<w>/pose/info stream (non-blocking, every sample counts for max roll); `gz model -p` is the
fallback when the stream is silent."""
import json, math, os, re, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gz_wrench import LinkWrench
from gz.msgs.pose_v_pb2 import Pose_V
from cmd_keepalive import CmdKeepAlive
W = os.environ['WORLD']
ST = {}; ST_LOCK = threading.Lock()
CP_Z = 0.28   # m above base_footprint origin (ground level), see WR.set below

def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            d = dict(x=p.position.x, y=p.position.y, z=p.position.z,
                     roll=math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                     pitch=math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
                     yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), wall=time.time())
            with ST_LOCK:
                ST.update(d); ST['max_roll'] = max(ST.get('max_roll', 0.0), abs(d['roll']))
            return
def gt_cli():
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
def gt():
    with ST_LOCK:
        s = dict(ST)
    return s if s and time.time() - s['wall'] < 2.0 else gt_cli()
WR = LinkWrench(W)          # raises (no REPORT) if the world has no ApplyLinkWrench subscriber, instead of fake zeros
WR.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
print(f'wind: ApplyLinkWrench connected after {WR.connect_s:.2f} s', file=sys.stderr, flush=True)
def wind(F):
    # wind acts at the centre of pressure of the body side area: main body box 0.40 x 0.326 m (0.13 m^2, the drag area
    # above), centre 0.12 + 0.16 = 0.28 m above base_footprint (URDF base_footprint_joint z 0.12, collision box z 0.16)
    WR.set(fy=F, offset=(0.0, 0.0, CP_Z))   # F = 0 -> clear
rclpy.init(); n = Node('wind', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
ka = CmdKeepAlive(pub)   # keeps /cmd_vel alive while gt() blocks
end = time.time() + 60
while n.count_subscribers('/cmd_vel') == 0 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def hold(sim_s, vx=0.0):
    ka.set(vx); t0 = now(); k = 0
    with ST_LOCK:
        ST['max_roll'] = 0.0
    worst = 0.0
    while now() - t0 < sim_s:
        rclpy.spin_once(n, timeout_sec=0.02); k += 1
        if k % 40 == 0 and not ST:
            worst = max(worst, abs(gt_cli()['roll']))       # fallback sampling only without the stream
    with ST_LOCK:
        return math.degrees(max(worst, ST.get('max_roll', 0.0))) if ST else math.degrees(worst)
rep = {}
try:
    hold(2.0)
    for v in (10, 20, 30):
        F = round(0.0924 * v * v, 1); a = gt(); wind(F); roll = hold(6.0); b = gt(); wind(0); hold(1.0)
        rep[f'rest_{v}ms'] = dict(force_N=F, drift_mm=round(1e3 * math.hypot(b['x'] - a['x'], b['y'] - a['y']), 1),
                                 roll_deg=round(math.degrees(b['roll']), 2), max_roll_deg=round(roll, 2))
        print(f'wind diag rest_{v}ms: roll {math.degrees(a["roll"]):.3f} -> {math.degrees(b["roll"]):.3f} deg, '
              f'z {a["z"]:.4f} -> {b["z"]:.4f} m, dy {1e3 * (b["y"] - a["y"]):.2f} mm', file=sys.stderr, flush=True)
    F = round(0.0924 * 400, 1); a = gt(); wind(F); hold(4.0, 0.3); b = gt(); wind(0)
    c, s = math.cos(a['yaw']), math.sin(a['yaw']); dx, dy = b['x'] - a['x'], b['y'] - a['y']
    rep['drive_0.3_wind_20ms'] = dict(force_N=F, forward_m=round(c * dx + s * dy, 3), side_drift_mm=round(1e3 * (-s * dx + c * dy), 1),
                                      heading_change_deg=round(math.degrees(b['yaw'] - a['yaw']), 2))
    print(f'wind diag drive: roll {math.degrees(b["roll"]):.3f} deg at the end', file=sys.stderr, flush=True)
finally:
    WR.clear(); ka.set()      # never leave a wind or a drive command on: sim_vc runs further tests in the same world
print('REPORT ' + json.dumps(rep))
# Teardown: gz-transport (python) + rclpy segfault together at interpreter exit (rc 139, seen 11 Dec run96) even with
# every gz subscription closed. The REPORT is complete, so close what we opened and leave without interpreter teardown.
sys.stdout.flush(); sys.stderr.flush()
try:
    WR.close(); n.destroy_node(); rclpy.shutdown()
except Exception:
    pass
os._exit(0)
