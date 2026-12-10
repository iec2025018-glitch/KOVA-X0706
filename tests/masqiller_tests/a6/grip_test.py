"""A6 grip measurements on the flat world (a6/flat_grip.sdf = masqiller_test + ApplyLinkWrench), robot heading +x.

 A drawbar: drive +x at 0.3 m/s, persistent backward force F = k*W on the root link (base_footprint: base_link is lumped into it), k = 0, 0.1, ...;
   slip = 1 - v_body / (omega * r) (omega = mean wheel joint speed), until the robot is pushed backwards.
 B climb: drive -x at 0.3 m/s with the slope's gravity component emulated on the root link (base_footprint: base_link is lumped into it)
   F = (+W sin th, 0, +W (1 - cos th)) (normal load W cos th, downhill pull W sin th); climbs while v > 0.
 C hold: wheels commanded 0 (velocity servo, 1.5 N m), same slope emulation, th up: slide angle.
 D lateral: crab travel at 0.3 m/s in direction delta (body frame), lateral force -y; drift angle.
Output: one line REPORT {json}. Env: WORLD (world name). Robot pose from gz transport /world/<w>/pose/info."""
import json, math, os, subprocess, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V

W_ = os.environ['WORLD']
M, R = 14.96, 0.040
W = M * 9.81
L = ['front_left', 'front_right', 'rear_left', 'rear_right']
STEP = float(os.environ.get('STEP_S', '3.0'))      # measuring window per step (sim s)
SETTLE = float(os.environ.get('SETTLE_S', '1.5'))

pose = {}
lock = threading.Lock()
def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            with lock:
                pose.update(t=t, x=p.position.x, y=p.position.y, z=p.position.z, yaw=yaw, roll=roll, pitch=pitch)
            return
gzn = GzNode()
gzn.subscribe(Pose_V, f'/world/{W_}/pose/info', on_pose)

def wrench(fx=0.0, fy=0.0, fz=0.0):
    subprocess.run(['gz', 'topic', '-t', f'/world/{W_}/wrench/clear', '-m', 'gz.msgs.Entity', '-p',
                    'name: "masqiller::base_footprint" type: LINK'], timeout=10)
    if fx or fy or fz:
        subprocess.run(['gz', 'topic', '-t', f'/world/{W_}/wrench/persistent', '-m', 'gz.msgs.EntityWrench', '-p',
                        f'entity {{name: "masqiller::base_footprint" type: LINK}} wrench {{force {{x: {fx} y: {fy} z: {fz}}}}}'],
                       timeout=10)

rclpy.init()
n = Node('a6_grip', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
js = {}
def on_js(m):
    js.update({k: (p, v) for k, p, v in zip(m.name, m.position, m.velocity)})
n.create_subscription(JointState, '/joint_states', on_js, 50)
end = time.time() + 90
while (n.count_subscribers('/cmd_vel') == 0 or not js or not pose) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9

def snap():
    with lock:
        return dict(pose)

def run(sim_s, vx=0.0, vy=0.0, sample=False, guard=None):
    """publish the Twist for sim_s seconds; with sample: mean wheel speeds and steering angles over the window.
    guard(pose) -> True aborts at once (force cleared): the robot is losing (pushed back / sliding)."""
    t = Twist(); t.linear.x = vx; t.linear.y = vy
    t0 = now(); om, st, k, it = [0.0] * 4, [0.0] * 4, 0, 0
    while now() - t0 < sim_s:   # keepalive-ok: pose comes from a subscription (snap()); the only gz call (wrench) is on the abort path, right before return
        pub.publish(t); rclpy.spin_once(n, timeout_sec=0.01); it += 1
        if sample and js:
            for i, l in enumerate(L):
                om[i] += js[f'{l}_wheel_joint'][1]; st[i] += js[f'{l}_steer_joint'][0]
            k += 1
        if guard is not None and it % 5 == 0 and guard(snap()):
            wrench()
            k = max(k, 1)
            return [o / k for o in om], [s / k for s in st], True
    k = max(k, 1)
    return [o / k for o in om], [s / k for s in st], False

def window(vx=0.0, vy=0.0, lose=None, lose_m=0.05):
    """settle + measuring window; lose = world unit vector of the losing direction: abort when the body has moved
    more than lose_m that way since the step began (so a lost step never builds up a large backward speed)"""
    p0 = snap()
    guard = None if lose is None else (lambda p: (p['x'] - p0['x']) * lose[0] + (p['y'] - p0['y']) * lose[1] > lose_m)
    _, _, ab = run(SETTLE, vx, vy, guard=guard)
    a = snap() if not ab else p0
    om, st, ab2 = run(0.0 if ab else STEP, vx, vy, sample=True, guard=guard)
    if ab:
        om, st = [float('nan')] * 4, [float('nan')] * 4
    b = snap()
    dt = max(b['t'] - a['t'], 1e-6)
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    c, s = math.cos(a['yaw']), math.sin(a['yaw'])
    return dict(vfx=(c * dx + s * dy) / dt, vfy=(-s * dx + c * dy) / dt, om=om, st=st, b=b, dt=dt, lost=ab or ab2)

def bad(p):
    return abs(p['roll']) > 0.5 or abs(p['pitch']) > 0.5

rep = dict(world=W_, surface=os.environ.get('SURFACE', '?'), W_N=round(W, 1), A_drawbar=[], B_climb=[], C_hold=[], D_lateral=[])
run(2.0)
start = snap()
rep['start'] = {k: round(v, 3) for k, v in start.items()}

# ---- A drawbar pull vs slip (drive +x)
for k in [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1]:
    wrench(fx=-k * W)
    y0 = snap()['yaw']
    r = window(vx=0.3, lose=(-math.cos(y0), -math.sin(y0)))
    om = sum(r['om']) / 4
    slip = 1 - r['vfx'] / (om * R) if abs(om) > 1e-3 else float('nan')
    rep['A_drawbar'].append(dict(DP_W=k, F_N=round(k * W, 1), v=round(r['vfx'], 4), omega=round(om, 2),
                                 slip=round(slip, 3), x=round(r['b']['x'], 2), lost=r['lost']))
    if r['lost'] or r['vfx'] < -0.02 or bad(r['b']):
        break
wrench(); run(2.0)

# ---- B climb emulated slope (drive -x, downhill = +x)
for th in [5, 10, 15, 20, 25, 30, 35, 40, 45]:
    a = math.radians(th)
    wrench(fx=W * math.sin(a), fz=W * (1 - math.cos(a)))
    r = window(vx=-0.3, lose=(1.0, 0.0))
    om = sum(r['om']) / 4
    slip = 1 - r['vfx'] / (om * R) if abs(om) > 1e-3 else float('nan')
    rep['B_climb'].append(dict(deg=th, tan=round(math.tan(a), 3), v=round(-r['vfx'], 4), omega=round(-om, 2),
                               slip=round(slip, 3), x=round(r['b']['x'], 2), lost=r['lost']))
    if r['lost'] or -r['vfx'] < -0.02 or bad(r['b']):
        break
wrench(); run(2.0)

# ---- C braked hold on the emulated slope (downhill = +x)
for th in [10, 15, 20, 25, 30, 35, 40, 45, 50]:
    a = math.radians(th)
    wrench(fx=W * math.sin(a), fz=W * (1 - math.cos(a)))
    r = window(lose=(1.0, 0.0), lose_m=0.10)
    rep['C_hold'].append(dict(deg=th, tan=round(math.tan(a), 3), slide_v=round(r['vfx'], 4),
                              wheel_omega=round(sum(r['om']) / 4, 3), x=round(r['b']['x'], 2), lost=r['lost']))
    if r['lost'] or r['vfx'] > 0.05 or bad(r['b']):
        break
wrench(); run(2.0)

# ---- D lateral: crab direction delta (body frame) at 0.3 m/s, side force along body -y
yaw0 = snap()['yaw']
for delta, k in [(0, 0.0), (0, 0.1), (0, 0.2), (0, 0.3), (0, 0.4), (30, 0.2), (60, 0.2), (90, 0.2)]:
    d = math.radians(delta)
    fy = -k * W
    wrench(fx=-fy * math.sin(yaw0) if k else 0.0, fy=fy * math.cos(yaw0))
    r = window(vx=0.3 * math.cos(d), vy=0.3 * math.sin(d), lose=(math.sin(yaw0), -math.cos(yaw0)), lose_m=1.0)
    vdir = math.degrees(math.atan2(r['vfy'], r['vfx']))
    om = sum(abs(o) for o in r['om']) / 4
    sp = math.hypot(r['vfx'], r['vfy'])
    rep['D_lateral'].append(dict(steer_deg=delta, Fy_W=k, steer_meas=round(math.degrees(sum(r['st']) / 4), 1),
                                 v=round(sp, 4), dir_deg=round(vdir, 2), drift_deg=round(vdir - delta, 2),
                                 v_side=round(-math.sin(d) * r['vfx'] + math.cos(d) * r['vfy'], 4),
                                 slip_long=round(1 - (math.cos(d) * r['vfx'] + math.sin(d) * r['vfy']) / (om * R), 3) if om > 1e-3 else None,
                                 y=round(r['b']['y'], 2), lost=r['lost'], roll_deg=round(math.degrees(r['b']['roll']), 1)))
    if bad(r['b']):
        break
wrench(); run(1.0)
print("REPORT " + json.dumps(rep), flush=True)
os._exit(0)   # gz-transport python teardown segfaults otherwise
