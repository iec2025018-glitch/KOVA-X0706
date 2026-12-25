# drop test, width sweep + live kinematics (odom vs ground truth), steering limit; MODE=side: hold on a side slope
import json, math, os, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
W = os.environ['WORLD']; LEGS = ['front_left', 'front_right', 'rear_left', 'rear_right']

def gt():
    o = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=30).stdout
    n = [list(map(float, l.strip(' []').split())) for l in o.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    (x, y, z), (r, p, yw) = n[-2], n[-1]
    return dict(x=x, y=y, z=z, r=math.degrees(r), p=math.degrees(p), yaw=yw)

class C(Node):
    def __init__(s):
        super().__init__('check_list', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10); s.wid = s.create_publisher(Float64, '/track_width_offset', 10)
        s.js = None; s.od = None; s.hist = []; s.v = (0., 0., 0.); s.w = None
        s.create_subscription(JointState, '/joint_states', s.on_js, 100)
        s.create_subscription(Odometry, '/odom', lambda m: setattr(s, 'od', m), 50)
    def on_js(s, m):
        s.js = dict(zip(m.name, m.position)); s.hist.append(s.js)
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def run(s, sim_s, v=(0., 0., 0.)):
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist(); t.linear.x, t.linear.y, t.angular.z = map(float, v); s.cmd.publish(t)
            if s.w is not None: s.wid.publish(Float64(data=float(s.w)))
            rclpy.spin_once(s, timeout_sec=0.02)
    def susp(s): return [round(1000 * s.js[f'{l}_suspension_joint'], 1) for l in LEGS]

def odo(m): return m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

rclpy.init(); n = C(); rep = {}
end = time.time() + 90
while (n.js is None or n.od is None or n.now() == 0) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
w0, s0 = time.time(), n.now(); n.run(5); rep['rtf'] = round((n.now() - s0) / (time.time() - w0), 2)
if os.environ.get('MODE') == 'side':
    for width in (-0.12, 0.108):
        n.w = width; n.run(6); a = gt(); n.run(6); b = gt()
        rep[f'width_{width}'] = dict(roll_deg=round(b['r'], 2), creep_mm=round(1000 * math.hypot(b['x'] - a['x'], b['y'] - a['y']), 1), susp_mm=n.susp(), tipped=abs(b['r']) > 45)
    print('REPORT ' + json.dumps(rep)); raise SystemExit
# drop 5 and 10 cm
for h in (0.05, 0.10):
    a = gt(); n.hist = []
    subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                    '--req', f'name: "masqiller" position {{x: {a["x"]} y: {a["y"]} z: {a["z"] + h}}} orientation {{w: {math.cos(a["yaw"] / 2)} z: {math.sin(a["yaw"] / 2)}}}'], capture_output=True, timeout=30)
    n.run(3); b = gt(); n.run(2); c = gt()
    sus = [x[f'{l}_suspension_joint'] for x in n.hist for l in LEGS]
    rep[f'drop_{int(h*1000)}mm'] = dict(susp_min_mm=round(1000 * min(sus), 1), susp_max_mm=round(1000 * max(sus), 1), settle_jitter_mm=round(1000 * abs(c['z'] - b['z']), 2), final_dz_mm=round(1000 * (c['z'] - a['z']), 1), tilt_deg=round(max(abs(c['r']), abs(c['p'])), 2))
# width sweep: track measured from joints, then drive + spin and compare odometry with ground truth
for width in (-0.12, 0.0, 0.108):
    t0 = n.now(); n.w = width; n.run(7)
    d = dict(cmd=width, left_m=round(n.js['width_left_joint'], 4), right_m=round(n.js['width_right_joint'], 4), stage3_m=round(n.js['left_width_stage3_joint'], 4), track_m=round(2 * 0.238 + n.js['width_left_joint'] + n.js['width_right_joint'], 3), susp_mm=n.susp())
    for name, v, sec in (('straight', (0.2, 0, 0), 5), ('spin', (0, 0, 0.8), 5)):
        a, oa = gt(), odo(n.od); n.run(sec, v); n.run(1.5); b, ob = gt(), odo(n.od)
        if name == 'spin':
            tr, od_ = wrap(b['yaw'] - a['yaw']), wrap(ob[2] - oa[2])
            d['spin'] = dict(true_deg=round(math.degrees(tr), 1), odom_deg=round(math.degrees(od_), 1), err_pct=round(100 * (od_ - tr) / tr, 1))
        else:
            tr, od_ = math.hypot(b['x'] - a['x'], b['y'] - a['y']), math.hypot(ob[0] - oa[0], ob[1] - oa[1])
            d['straight'] = dict(true_m=round(tr, 3), odom_m=round(od_, 3), err_pct=round(100 * (od_ - tr) / tr, 1))
    rep[f'width_{width}'] = d
# steering limit and angle flip: command headings past the +/-90 deg stop
n.w = 0.0; n.run(6)
for deg in (0, 45, 90, 100, 135, 180, -90):
    a = gt(); n.hist = []; v = (0.2 * math.cos(math.radians(deg)), 0.2 * math.sin(math.radians(deg)), 0); n.run(3.5, v); b = gt()
    st = [abs(x[f'{l}_steer_joint']) for x in n.hist for l in LEGS]
    head = math.degrees(wrap(math.atan2(b['y'] - a['y'], b['x'] - a['x']) - a['yaw']))
    rep[f'heading_{deg}'] = dict(true_deg=round(head, 1), err_deg=round((head - deg + 180) % 360 - 180, 1), max_steer_deg=round(math.degrees(max(st)), 1), yaw_jerk_deg=round(math.degrees(wrap(b['yaw'] - a['yaw'])), 1))
    n.run(1)
print('REPORT ' + json.dumps(rep))
