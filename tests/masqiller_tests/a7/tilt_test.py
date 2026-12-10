"""A7 tilt test: tilt the world's gravity at runtime (/world/<w>/set_physics, gz.msgs.Physics.gravity) and sweep it
slowly until the uphill wheels unload (tip), then set gravity back to vertical and do the next case.

Env: WORLD, WIDTH (arm travel per side), HEIGHTS (comma list), CASES (comma list of roll_right, pitch_fwd, pitch_back,
pitch_fwd_steer0), OUT (json path), PRED (json {case@h: predicted deg}) for the sweep start, RATE (deg/s slow sweep).
Wheel load = suspension spring (k = 1910 N/m, ref -19.2 mm) + unsprung weight, so the suspension joint is a load cell.
"""
import json, math, os, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist
from gz.transport import Node as GzNode
from gz.msgs.physics_pb2 import Physics
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.entity_factory_pb2 import EntityFactory
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from cog import Robot, rpy2R
RB = Robot()

WORLD = os.environ.get('WORLD', 'a7tilt')
WIDTH = float(os.environ.get('WIDTH', '0'))
HEIGHTS = [float(v) for v in os.environ.get('HEIGHTS', '0,0.04,0.08').split(',')]
CASES = os.environ.get('CASES', 'roll_right').split(',')
OUT = os.environ.get('OUT', '/tmp/a7.json')
PRED = json.loads(os.environ.get('PRED', '{}'))
RATE = float(os.environ.get('RATE', '0.3'))
G, K, REF, MU = 9.81, 1910.0, -0.0192053, 0.5413   # MU: unsprung mass per corner (carrier + wheel), kg
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
UP = {'roll_right': ['front_left', 'rear_left'], 'pitch_fwd': ['rear_left', 'rear_right'],
      'pitch_back': ['front_left', 'front_right'], 'pitch_fwd_steer0': ['rear_left', 'rear_right']}

rclpy.init()
n = Node('a7_tilt', parameter_overrides=[Parameter('use_sim_time', value=True)])
js = {}
def on_js(m):
    js.update({nm: (p, v, (m.effort[i] if i < len(m.effort) else float('nan'))) for i, (nm, p, v) in enumerate(zip(m.name, m.position, m.velocity))})
n.create_subscription(JointState, '/joint_states', on_js, 50)
p_h = n.create_publisher(Float64, '/ride_height', 10)
p_w = n.create_publisher(Float64, '/track_width_offset', 10)
p_v = n.create_publisher(Twist, '/cmd_vel', 10)

gz = GzNode()
pose = {}
lock = threading.Lock()
def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            with lock:
                pose.update(x=p.position.x, y=p.position.y, z=p.position.z, roll=roll, pitch=pitch, yaw=yaw,
                            t=msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec)
gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', on_pose)


def set_g(vec):
    req = Physics(); req.max_step_size = 0.001; req.real_time_factor = 1.0
    req.gravity.x, req.gravity.y, req.gravity.z = vec
    ok, rep = gz.request(f'/world/{WORLD}/set_physics', req, Physics, Boolean, 2000)
    return ok and rep.data


now = lambda: n.get_clock().now().nanoseconds * 1e-9
def spin(sec):
    t0 = now(); w0 = time.time()
    while now() - t0 < sec and time.time() - w0 < 30 * sec + 30:
        rclpy.spin_once(n, timeout_sec=0.01)

def load(c, cos_t=1.0):
    return K * (js.get(f'{c}_suspension_joint', (0.0, 0.0, 0.0))[0] - REF) + MU * G * cos_t

def clearance():
    """lowest point of each wheel cylinder above the ground (m), from the model pose (= base_footprint) + FK."""
    with lock: p = dict(pose)
    q = {nm: v[0] for nm, v in js.items()}
    T = RB.fk(q, apply_mimic=False)   # followers are real joints in sim: use their measured positions
    Rb = rpy2R(p['roll'], p['pitch'], p['yaw']); pb = np.array([p['x'], p['y'], p['z']])
    out = {}
    for c in C:
        R, pw = T[f'{c}_wheel']; Rw = Rb @ R; cw = pb + Rb @ pw; a = Rw[:, 1]
        out[c] = cw[2] - 0.040 * math.sqrt(max(0.0, 1 - a[2] ** 2)) - 0.015 * abs(a[2])
    return out

lip_for = None
def spawn_lip(gap=0.003):
    """LIP=dynamic: spawn a 3 mm stop lip just outside the right wheels' outer faces, aligned with the robot as it
    stands (measured pose + FK), so both downhill wheels meet it together."""
    with lock: p = dict(pose)
    T = RB.fk({nm: v[0] for nm, v in js.items()}, apply_mimic=False)
    Rb = rpy2R(p['roll'], p['pitch'], p['yaw']); pb = np.array([p['x'], p['y'], p['z']])
    pts = []
    for c in ('rear_right', 'front_right'):
        R, pw = T[f'{c}_wheel']; a = (Rb @ R)[:, 1]; cw = pb + Rb @ pw
        a2 = np.array([a[0], a[1]]) / math.hypot(a[0], a[1])
        pts.append(np.array([cw[0], cw[1]]) - (0.015 + gap) * a2)      # -a = outward for the right wheels
    d = pts[1] - pts[0]; yaw = math.atan2(d[1], d[0]); nrm = np.array([math.sin(yaw), -math.cos(yaw)])
    c = 0.5 * (pts[0] + pts[1]) + 0.010 * nrm
    sdf = (f'<sdf version="1.9"><model name="lip_{int(1e3 * WIDTH)}"><static>true</static>'
           f'<pose>{c[0]:.5f} {c[1]:.5f} 0.0015 0 0 {yaw:.6f}</pose><link name="link"><collision name="c">'
           '<geometry><box><size>3.0 0.02 0.003</size></box></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2>'
           '</ode></friction></surface></collision></link></model></sdf>')
    req = EntityFactory(); req.sdf = sdf
    ok, rep = gz.request(f'/world/{WORLD}/create', req, EntityFactory, Boolean, 5000)
    spin(1.0)
    print('LIP', ok, rep.data if ok else None, f'centre {c[0]:.4f} {c[1]:.4f} yaw {math.degrees(yaw):.2f} deg', flush=True)
    return dict(ok=bool(ok and rep.data), centre=[round(c[0], 5), round(c[1], 5)], yaw_deg=round(math.degrees(yaw), 3))

def snap():
    with lock: p = dict(pose)
    d = dict(t=round(now(), 3), pose={k: round(v, 5) for k, v in p.items()},
             susp_mm={c: round(1e3 * js.get(f'{c}_suspension_joint', (0.0, 0.0, 0.0))[0], 2) for c in C},
             lift_mm={c: round(1e3 * js[f'{c}_lift_joint'][0], 2) for c in C},
             steer_deg={c: round(math.degrees(js[f'{c}_steer_joint'][0]), 2) for c in C},
             width_mm=[round(1e3 * js['width_left_joint'][0], 2), round(1e3 * js['width_right_joint'][0], 2)],
             wheel_eff={c: round(js[f'{c}_wheel_joint'][2], 3) for c in C})
    return d

def nudge(vx, vy, target_deg, tmax=8.0):
    """drive slowly so the modules steer to target_deg, then stop (driver holds the angle, wheels braked)."""
    t0 = now()
    while now() - t0 < tmax:
        p_v.publish(Twist(linear=type(Twist().linear)(x=vx, y=vy))); spin(0.05)
        if all(abs(abs(math.degrees(js[f'{c}_steer_joint'][0])) - target_deg) < 1.0 for c in C) and now() - t0 > 1.0:
            break
    for _ in range(10): p_v.publish(Twist()); spin(0.05)
    spin(2.0)

# ---------------------------------------------------------------- start
w0 = time.time()
while (not js or not pose or now() < 1.0) and time.time() - w0 < 120: rclpy.spin_once(n, timeout_sec=0.05)
rep = dict(world=WORLD, width=WIDTH, heights=HEIGHTS, cases=CASES, rate=RATE, start=snap(), runs=[])
print('start', json.dumps(rep['start']), flush=True)
set_g((0, 0, -G))
# track width
def set_width(wv):
    t0 = now()
    while now() - t0 < 15:
        p_w.publish(Float64(data=wv)); spin(0.2)
        if all(abs(js[j][0] - wv) < 0.001 for j in ('width_left_joint', 'width_right_joint')) and now() - t0 > 2: break
    spin(2.0)
set_width(WIDTH)
rep['after_width'] = snap()
cur_steer = None


def sweep(case, h):
    global cur_steer
    want = 90.0 if case in ('pitch_fwd', 'pitch_back') else 0.0
    if cur_steer != want:
        nudge(0.0, 0.02, 90.0) if want == 90.0 else nudge(0.02, 0.0, 0.0)
        cur_steer = want
    set_g((0, 0, -G)); spin(2.0)
    global lip_for
    if case == 'roll_right' and os.environ.get('LIP') == 'dynamic' and lip_for != WIDTH:
        rep.setdefault('lips', []).append(dict(width=WIDTH, **spawn_lip())); lip_for = WIDTH
    t0 = now()
    while now() - t0 < h / 0.012 + 4:
        p_h.publish(Float64(data=h)); spin(0.25)
    spin(2.0)
    static = snap()
    static['loads_N'] = {c: round(load(c), 2) for c in C}
    with lock: yaw = pose['yaw']
    bdir = {'roll_right': (0, -1), 'pitch_fwd': (1, 0), 'pitch_back': (-1, 0), 'pitch_fwd_steer0': (1, 0)}[case]
    u = (math.cos(yaw) * bdir[0] - math.sin(yaw) * bdir[1], math.sin(yaw) * bdir[0] + math.cos(yaw) * bdir[1])
    pred = PRED.get(f'{case}@{h}@{WIDTH}', PRED.get(f'{case}@{h}', 35.0))
    th_fast = max(0.0, pred - 7.0)
    ups = UP[case]
    rec, th, tip, reason = [], 0.0, None, 'max'
    cl0 = clearance(); static['clearance_mm'] = {c: round(1e3 * v, 2) for c, v in cl0.items()}
    with lock: x0, y0, roll0, pitch0 = pose['x'], pose['y'], pose['roll'], pose['pitch']
    t_last = now(); unl_t = None
    while th < pred + 14.0:
        t = now(); dt = t - t_last; t_last = t
        th += (4.0 if th < th_fast else RATE) * dt
        tr = math.radians(th)
        set_g((G * math.sin(tr) * u[0], G * math.sin(tr) * u[1], -G * math.cos(tr)))
        spin(0.04)
        with lock: p = dict(pose)
        body = (p['roll'] - roll0) if case == 'roll_right' else (p['pitch'] - pitch0)
        lu = sum(K * (js.get(f'{c}_suspension_joint', (0.0, 0.0, 0.0))[0] - REF) for c in ups)     # spring forces (N)
        ld = sum(K * (js.get(f'{c}_suspension_joint', (0.0, 0.0, 0.0))[0] - REF) for c in C if c not in ups)
        cl = clearance(); cu = min(cl[c] - cl0[c] for c in ups)
        rec.append([round(now(), 3), round(th, 3), round(math.degrees(body), 3), round(lu, 2), round(ld, 2),
                    round(1e3 * math.hypot(p['x'] - x0, p['y'] - y0), 1), round(1e3 * cu, 2)] +
                   [round(1e3 * js.get(f'{c}_suspension_joint', (0.0, 0.0, 0.0))[0], 2) for c in C])
        # stop: both uphill wheels 4 mm off the ground, the body 14 deg over, or the robot rolls away
        if cu > 0.004: reason = 'uphill_lifted_4mm'; break
        if abs(math.degrees(body)) > 14.0: reason = 'body_angle'; break
        if math.hypot(p['x'] - x0, p['y'] - y0) > 0.15: reason = 'moved_150mm'; break
    set_g((0, 0, -G)); spin(4.0)
    after = snap()
    # tip angle: slope angle at which both uphill wheels left the ground (> 0.5 mm, for good: last crossing)
    k = len(rec)
    while k > 0 and rec[k - 1][6] > 0.5: k -= 1
    first = rec[k] if k < len(rec) and rec[-1][6] > 0.5 else None
    res = dict(case=case, h=h, width=WIDTH, pred=pred, reason=reason, tip_deg=first[1] if first else None,
               slide_mm_at_tip=first[5] if first else None, body_at_tip_deg=first[2] if first else None,
               static=static, after=after, n=len(rec), rec=rec[::2])
    print('CASE', json.dumps({k: v for k, v in res.items() if k not in ('rec', 'static', 'after')}), flush=True)
    return res


for case in CASES:
    if case.startswith('W='):          # change track width mid-run (modules end up sideways: re-straightened)
        WIDTH = float(case[2:]); set_g((0, 0, -G)); p_h.publish(Float64(data=0.0)); spin(8.0)
        set_width(WIDTH); cur_steer = None; continue
    hs = [float(case.split('@')[1])] if '@' in case else HEIGHTS
    case = case.split('@')[0]
    for h in hs:
        try:
            rep['runs'].append(sweep(case, h))
        except Exception as e:      # keep the other cases
            print('ERR', case, h, repr(e), flush=True); set_g((0, 0, -G)); spin(3.0)
        json.dump(rep, open(OUT, 'w'))
rep['end'] = snap()
json.dump(rep, open(OUT, 'w'))
print('REPORT ' + json.dumps({'tips': [(r['case'], r['h'], r['tip_deg'], r['reason']) for r in rep['runs']]}), flush=True)
sys.stdout.flush(); os._exit(0)      # skip gz-transport teardown (segfaults at interpreter exit)
