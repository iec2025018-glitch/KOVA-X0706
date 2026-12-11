#!/usr/bin/env python3
"""Load-balancing tip test on a tilting table (world lb_tilt, gen_lb_world.py).

For each case: the table is set level, the robot is put at the table centre (set_pose), lifts reset to 0, width set,
then the leveller configuration is started as a subprocess (as masqiller_tests/lev_drive.py does). The table then
steps 0 -> 5 -> ... -> STEP_MAX deg (0.5 deg/s, 10 s hold, snapshot at the end of each hold) and afterwards ramps at
RAMP deg/s until the robot tips (both uphill wheels unloaded for 0.3 s), slides (> 50 mm along the table) or
reaches 50 deg. Then the table goes back to 0.

Per snapshot: table angle, body world roll/pitch (gz pose), spring and lift positions, lift efforts, wheel loads
(spring k (s - s_ref); lift-effort estimate), min load, guard-style margin from the body roll/pitch
(stability_guard.py formula), lift-command reversals (oscillation check).
Env: CASES (comma list of names from CASE_DEFS), OUT (json), STEP_MAX (25), RAMP (0.3)
"""
import json, math, os, subprocess, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from geometry_msgs.msg import Twist
from gz.transport import Node as GzNode
from gz.msgs.double_pb2 import Double
from gz.msgs.model_pb2 import Model
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

W = os.environ.get('WORLD', 'lb_tilt')
OUT = os.environ.get('OUT', os.path.expanduser('~/swerve_metrics/research/load_balancing/sim/tilt_results.json'))
STEP_MAX = float(os.environ.get('STEP_MAX', '25'))
RAMP = float(os.environ.get('RAMP', '0.3'))
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
K, REF, M_BELOW = 1910.0, -0.0192053, 2.17
# load_spring_N = K (s - REF) is the raw spring force, NOT the wheel load (11 Dec 2026 spring-load audit,
# ~/swerve_metrics/masqiller_tests/results/proposed_springload.patch): (1) the spring carries only the sprung mass, the
# wheel + carrier (M_UNSPRUNG) hang below it; (2) DART's implicit joint spring/damper biases the resting spring force by
# 1 + beta, beta = (h D + h^2 K)(1/M_UNSPRUNG + 1/M_CORNER) (= 0.170 at h = 1 ms, 0.349 at 2 ms). At 1 ms the two
# nearly cancel at rest (sum 151.4 vs 150.9 N), but the spread between corners is 17 % too large and K (s - REF) = 0
# means the wheel still carries ~5.3 N. load_wheel_N = K (s - REF) / (1 + beta) + M_UNSPRUNG g is the wheel load
# (spring off its stops). The tip criterion below still uses load_spring_N (kept: comparable with the earlier cases).
M_UNSPRUNG, M_CORNER, D_SUSP = 0.541, 1.625, 67.0
H_STEP = float(os.environ.get('PHYSICS_STEP', '0.001'))            # s: lb_tilt.sdf max_step_size (1 ms)


def _explicit_spring():
    """True when the installed model uses the explicit spring (springload part 3, post-group-3 bundle): the
    suspension joints are driven by gz JointPositionController plugins instead of <springStiffness>. Then there is
    no DART bias and the target q_ref = REF + M_UNSPRUNG g / K, so K (s - REF) already IS the wheel load.
    Override with SPRING_MODEL=explicit|implicit."""
    m = os.environ.get('SPRING_MODEL', '')
    if m in ('explicit', 'implicit'):
        return m == 'explicit'
    try:
        from ament_index_python.packages import get_package_share_directory
        x = open(os.path.join(get_package_share_directory('masqiller_description'), 'urdf',
                              'masqiller_gazebo.xacro')).read()
        return 'suspension_joint</joint_name>' in x and 'JointPositionController' in x
    except Exception:
        return False


EXPLICIT_SPRING = _explicit_spring()
TABLES = {'table_a': 0.0, 'table_b': 6.0}
Z_TOP = 0.625
LB = ['load_mode:=load', 'lean_mode:=margin', 'traction_mode:=false', 'width_hint:=true', 'tilt_source:=orientation']
CASE_DEFS = {
    # name: (table, yaw, width, leveller params or None, fused imu)
    'roll_narrow_off': ('table_a', 0.0, -0.12, None, False),
    'roll_narrow_level': ('table_a', 0.0, -0.12, [], False),
    'roll_narrow_lb': ('table_a', 0.0, -0.12, LB, False),
    'roll_narrow_lb_fused': ('table_a', 0.0, -0.12, LB[:-1] + ['imu_topic:=/imu/data_fused', 'tilt_source:=auto'], True),
    'roll_mid_off': ('table_a', 0.0, 0.0, None, False),
    'roll_mid_level': ('table_a', 0.0, 0.0, [], False),
    'roll_mid_lb': ('table_a', 0.0, 0.0, LB, False),
    'pitch_off': ('table_b', -math.pi / 2, 0.0, None, False),
    'pitch_level': ('table_b', -math.pi / 2, 0.0, [], False),
    'pitch_lb': ('table_b', -math.pi / 2, 0.0, LB, False),
}
CASES = os.environ.get('CASES', ','.join(CASE_DEFS)).split(',')

rclpy.init()
n = Node('lb_tilt', parameter_overrides=[Parameter('use_sim_time', value=True)])
js, misc = {}, {'mode': '', 'lcmd': None, 'loads': None, 'hint': None}
def on_js(m):
    for i, nm in enumerate(m.name):
        js[nm] = (m.position[i], m.velocity[i] if i < len(m.velocity) else 0.0, m.effort[i] if i < len(m.effort) else float('nan'))
n.create_subscription(JointState, '/joint_states', on_js, 50)
n.create_subscription(String, '/corner_leveler/mode', lambda m: misc.__setitem__('mode', m.data), 10)
n.create_subscription(Float64MultiArray, '/lift_controller/commands', lambda m: misc.__setitem__('lcmd', list(m.data)), 20)
n.create_subscription(Float64MultiArray, '/corner_leveler/loads', lambda m: misc.__setitem__('loads', list(m.data)), 10)
n.create_subscription(Float64, '/corner_leveler/width_hint', lambda m: misc.__setitem__('hint', m.data), 10)
p_w = n.create_publisher(Float64, '/track_width_offset', 10)
p_l = n.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
p_v = n.create_publisher(Twist, '/cmd_vel', 10)
gz = GzNode()
lock = threading.Lock()
pose, tab = {}, {}
def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            with lock:
                pose.update(x=p.position.x, y=p.position.y, z=p.position.z,
                            roll=math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                            pitch=math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))),
                            yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
gz.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
for t in TABLES:
    gz.subscribe(Model, f'/lb/{t}/state', lambda m, t=t: tab.__setitem__(t, m.joint[0].axis1.position if m.joint else 0.0))
tpub = {t: gz.advertise(f'/lb/{t}/cmd', Double) for t in TABLES}
now = lambda: n.get_clock().now().nanoseconds * 1e-9


def spin(sec, fn=None):
    t0 = now(); w0 = time.time()
    while now() - t0 < sec and time.time() - w0 < 40 * sec + 30:
        rclpy.spin_once(n, timeout_sec=0.01)
        if fn:
            fn()


def table_cmd(t, deg):
    m = Double(); m.data = math.radians(deg); tpub[t].publish(m)


def set_pose(x, y, z, yaw):
    req = Pose(); req.name = 'masqiller'
    req.position.x, req.position.y, req.position.z = x, y, z
    req.orientation.w, req.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
    ok, rep = gz.request(f'/world/{W}/set_pose', req, Pose, Boolean, 3000)
    return ok


def loads():
    s = [js.get(f'{c}_suspension_joint', (0, 0, 0))[0] for c in C]
    e = [js.get(f'{c}_lift_joint', (0, 0, float('nan')))[2] for c in C]
    return [K * (v - REF) for v in s], [abs(v) + M_BELOW * 9.81 for v in e], s


def wheel_loads(s):
    if EXPLICIT_SPRING:       # explicit spring: unbiased, and REF already includes the unsprung weight
        return [K * (v - REF) for v in s]
    h = H_STEP
    beta = (h * D_SUSP + h * h * K) * (1.0 / M_UNSPRUNG + 1.0 / M_CORNER)
    return [K * (v - REF) / (1.0 + beta) + M_UNSPRUNG * 9.81 for v in s]


def guard_margin(roll, pitch, width, lift_mean):
    """stability_guard.py formula (A7 table, 10 Dec CoG; read-only copy for evaluation)"""
    g = (math.sin(pitch), -math.sin(roll) * math.cos(pitch), -math.cos(roll) * math.cos(pitch))
    hy = 0.238 + width; h = 0.1749 + 0.42 * lift_mean; hx = 0.1403
    side_loss = 5.3 + (1.9 - 5.3) * (width + 0.12) / 0.12 if width < 0 else 1.9 + (1.4 - 1.9) * width / 0.108
    worst = 90.0
    for (nx, ny), d, loss in (((1, 0), hx, 3.5), ((-1, 0), hx, 3.5), ((0, 1), hy, side_loss), ((0, -1), hy, side_loss)):
        lim = math.degrees(math.atan2(d, h)) - loss
        tilt = math.degrees(math.atan2(g[0] * nx + g[1] * ny, -g[2]))
        worst = min(worst, lim - tilt)
    return worst


def snap(t, ang):
    with lock:
        p = dict(pose)
    ls, le, s = loads()
    lifts = [js.get(f'{c}_lift_joint', (0, 0, 0))[0] for c in C]
    w = js.get('width_left_joint', (0, 0, 0))[0]
    return dict(t=round(now(), 2), table_deg=round(ang, 2), table_meas_deg=round(math.degrees(tab.get(t, 0.0)), 2),
                roll_deg=round(math.degrees(p.get('roll', 0)), 2), pitch_deg=round(math.degrees(p.get('pitch', 0)), 2),
                susp_mm=[round(1e3 * v, 2) for v in s], lift_mm=[round(1e3 * v, 1) for v in lifts],
                load_spring_N=[round(v, 1) for v in ls], load_effort_N=[round(v, 1) for v in le],
                load_wheel_N=[round(v, 1) for v in wheel_loads(s)], physics_step_ms=round(1e3 * H_STEP, 3), spring_model='explicit' if EXPLICIT_SPRING else 'implicit',
                min_load_N=round(min(max(0.0, v) for v in ls), 1),
                guard_margin_deg=round(guard_margin(p.get('roll', 0), p.get('pitch', 0), w, sum(lifts) / 4), 2),
                mode=misc['mode'], lev_loads=misc['loads'], width_hint=misc['hint'],
                pos=[round(p.get('x', 0), 4), round(p.get('y', 0), 4), round(p.get('z', 0), 4)])


def start_leveller(params, fused, tag):
    procs = []
    logd = os.path.expanduser('~/swerve_metrics/research/load_balancing/sim/logs')
    if fused:
        procs.append(subprocess.Popen(['ros2', 'run', 'masqiller_description', 'imu_fusion.py', '--ros-args', '-p', 'use_sim_time:=true'],
                                      stdout=open(f'{logd}/fusion_{tag}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
    if params is not None:
        args = ['ros2', 'run', 'masqiller_description', 'corner_leveler.py', '--ros-args', '-p', 'use_sim_time:=true']
        for q in params:
            args += ['-p', q]
        procs.append(subprocess.Popen(args, stdout=open(f'{logd}/lev_{tag}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
    return procs


def stop(procs):
    for p in procs:
        p.send_signal(2)
    for p in procs:
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()


def run_case(name):
    t, yaw, width, params, fused = CASE_DEFS[name]
    x0 = TABLES[t]
    for tt in TABLES:
        table_cmd(tt, 0.0)
    spin(2.0)
    p_l.publish(Float64MultiArray(data=[0.0] * 4)); spin(1.0)
    set_pose(x0, 0.0, Z_TOP + 0.03, yaw); spin(3.0)
    for _ in range(40):
        p_w.publish(Float64(data=width)); p_l.publish(Float64MultiArray(data=[0.0] * 4)); spin(0.25)
        wl = js.get('width_left_joint', (0, 0, 0))[0]
        if abs(wl - width) < 0.002 and all(abs(js.get(f'{c}_lift_joint', (0,))[0]) < 0.002 for c in C):
            break
    set_pose(x0, 0.0, Z_TOP + 0.03, yaw); spin(4.0)        # re-centre after the width change
    procs = start_leveller(params, fused, name)
    spin(6.0)
    rep = dict(case=name, table=t, width=width, params=params, fused=fused, steps=[], start=snap(t, 0.0))
    p0 = (pose.get('x', 0), pose.get('y', 0), pose.get('z', 0))
    lc_hist = []
    def watch():
        if misc['lcmd'] is not None:
            lc_hist.append((now(), list(misc['lcmd'])))
    ang = 0.0
    up = ['front_left', 'rear_left'] if t == 'table_a' else (['front_left', 'front_right'] if yaw > 0 else ['rear_left', 'rear_right'])
    # table_a: +y edge rises, robot yaw 0 -> left side uphill. table_b, yaw -90: robot +x points to -y (downhill) -> rear uphill
    result = dict(outcome='max', tip_deg=None)
    target = 5.0
    while target <= STEP_MAX + 1e-6:
        while ang < target:
            ang = min(target, ang + 0.5 * 0.05); table_cmd(t, ang); spin(0.05, watch)
        spin(10.0, watch)
        rep['steps'].append(snap(t, ang))
        print(name, json.dumps(rep['steps'][-1]), flush=True)
        target += 5.0
    # continuous ramp to tip / slide
    low_t = None
    while ang < 50.0:
        ang += RAMP * 0.05; table_cmd(t, ang); spin(0.05, watch)
        ls, le, _ = loads()
        upl = [ls[C.index(c)] for c in up]
        if max(upl) < 2.0:
            low_t = low_t or now()
            if now() - low_t > 0.3:
                result = dict(outcome='tip', tip_deg=round(ang, 2), at=snap(t, ang)); break
        else:
            low_t = None
        with lock:
            p = dict(pose)
        # slide: displacement in the table plane (y' = y cos a + (z - z0) sin a) since the start of the ramp
        a = math.radians(ang)
        if abs(p['x'] - p0[0]) > 0.08 or abs((p["y"] * math.cos(a) + (p['z'] - Z_TOP) * math.sin(a)) - p0[1]) > 0.08:
            result = dict(outcome='slide', tip_deg=round(ang, 2), at=snap(t, ang)); break
        if int(ang * 20) % 40 == 0:
            rep.setdefault('ramp', []).append(snap(t, ang))
    print(name, 'RESULT', json.dumps(result), flush=True)
    rep['result'] = result
    # oscillation: count lift-command direction reversals > 0.5 mm during the holds
    rev = 0
    for k in range(4):
        last_dir, last_v = 0, None
        for _, v in lc_hist:
            if last_v is None:
                last_v = v[k]; continue
            d = v[k] - last_v
            if abs(d) > 0.0005:
                dr = 1 if d > 0 else -1
                if last_dir and dr != last_dir:
                    rev += 1
                last_dir, last_v = dr, v[k]
    rep['lift_reversals_gt_0p5mm'] = rev
    while ang > 0:
        ang = max(0.0, ang - 10.0 * 0.05); table_cmd(t, ang); spin(0.05)
    stop(procs)
    spin(3.0)
    return rep


w0 = time.time()
while (not js or not pose) and time.time() - w0 < 120:
    rclpy.spin_once(n, timeout_sec=0.05)
spin(3.0)
allr = json.load(open(OUT)) if os.path.exists(OUT) else {}
for c in CASES:
    r = run_case(c)
    allr[c] = r
    json.dump(allr, open(OUT, 'w'), indent=1)
    print('REPORT', json.dumps(dict(case=c, result=r['result'], reversals=r['lift_reversals_gt_0p5mm'],
                                    steps=[(s['table_deg'], s['min_load_N'], s['guard_margin_deg'], s['roll_deg'], s['pitch_deg'])
                                           for s in r['steps']])), flush=True)
print('DONE')
