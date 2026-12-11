#!/usr/bin/env python3
"""Load-balancing drive tests on validation_courses (A10 world), leveller off / level (10 Dec default) / lb profile.

Cases (env CASES, default all; env CONFIGS default off,level,lb):
  side_<a>_<w>   C2 side slope a = 15 | 20 deg, w = narrow | mid: rest 25 s (posture), vx 0.10 along the contour
                 12 s, stop 8 s. Metrics: min wheel load, guard-style tip margin, roll, downhill drift (slip).
  up_<a>         C1 uphill a = 5 | 10 deg (motor model, JGB37 330 rpm): rest 8 s on the floor 1 m before the board,
                 vx 0.15 for 16 s, hold 5 s, vx -0.15 for 10 s. Metrics: progress up the board, outcome, pitch, loads.
  pit            C8 pit_wheel_in (FL over the 200 x 200 x 75 mm hole): rest 30 s; loads, roll, pitch.
  trac_<lane>    traction-mode actuation check (lane flat | side15): lb profile + traction_mode, a synthetic
                 /terrain/wheel_states flags the front-left wheel SLIPPING for 15 s (t 15..30 s), OK otherwise;
                 FL load and the diagonal load share before / during / after. Only config 'lb' is meaningful.
  rocks          C9 rock garden: rest 5 s, vx 0.10 for 40 s, stop 5 s; load spread, min load, roll/pitch, oscillation.
Wheel load = spring k (s - s_ref) (A7 calibration; saturates at the bump stop, 54.9 N) and, as a cross-check, the lift
screw force from the joint effort + the 2.17 kg below the screw. Prints REPORT lines; json to OUT.
Env RUNS (optional): explicit comma list of case|config pairs, run in that order instead of CASES x CONFIGS.

11 Dec side-placement fix (same bug as reconfig_bt/probe.py probe1, fixed there for probe3): side_15/20_narrow tipped
at rest (roll 105-180 deg) in every config, including leveller off, although the static model gives a 27.7 deg tip
angle for the 236 mm track. Two harness causes: (1) the C2 START pose is a LEVEL drop from z = hmid + 0.238 tan(a) +
0.12 (sized for the home track; downhill wheels fall ~0.2 m), and (2) after a width change the driver's width
feed-forward leaves the modules at +-90 deg (held at zero speed), so the wheels roll freely downhill. Now: modules are
re-aligned to 0 deg after the width change, side / trac_side15 are placed ON the board (roll = slope, base_footprint on
the contact plane + 10 mm), and a placement check after the settle is stored as `placed` (roll within 5 deg of the
slope, |dy| < 0.10 m). side_*_mid rows from before this fix used the old level drop.

11 Dec harness3 (drive2 review): (1) two `placed: false` rows read a STALE pose (dy -17.5 / -20.0, roll 0 = the staging
spot) at sample 10; two more failed the 5 deg roll tolerance at roll 25.2 on 20 deg, which is the natural spring lean.
The placement check now runs after a 2 s settle and BEFORE the leveller starts (so it checks the placement, not the
leveller), on poses received after the teleport (gz pose callback wall-stamped; waits up to 30 s wall for a fresh pose
on the lane), averaged over 1 s, and accepts roll in [slope - 2, slope + 0.32 slope + 2] deg (spring-lean model:
~0.26-0.29 x slope measured, 4.3 deg at 15, 5.3 deg at 20). (2) trac_side15|lb never actuated (lifts 0, FL load = off)
although lb levelled on the same slope in side_15/20_*|lb and level did in trac_side15|level: the leveller process
gave no sign of life (no traceback, no output) -- it ran in the same window in which every newly started ROS process
of the reconfig mix3 campaign got no topics at all. A started leveller now has to publish /corner_leveler/mode (it
does so every step once it has /joint_states) within 30 s wall, else it is restarted (3 attempts) and the row is
marked invalid (leveller_ok false); `modes` now also covers the trac rows (sample list T), and mode counts are kept.
"""
import json, math, os, re, subprocess, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from geometry_msgs.msg import Twist
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

W = os.environ.get('WORLD', 'validation_courses')
OUT = os.environ.get('OUT', os.path.expanduser('~/swerve_metrics/research/load_balancing/sim/drive_results.json'))
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
K, REF, M_BELOW = 1910.0, -0.0192053, 2.17
LB = ['load_mode:=load', 'lean_mode:=margin', 'traction_mode:=false', 'width_hint:=true', 'tilt_source:=orientation']
CONF = {'off': None, 'level': [], 'lb': LB}
CONFIGS = os.environ.get('CONFIGS', 'off,level,lb').split(',')
CASES = os.environ.get('CASES', 'side_15_narrow,side_20_narrow,side_15_mid,side_20_mid,up_5,up_10,pit,rocks').split(',')
SIDE = {15: (17.5, 0.342), 20: (20.0, 0.415), 10: (15.0, 0.268)}
UP = {5: 2.5, 10: 5.0}
BOARD_W = 1.22                                     # C2 board width (validation_courses generator)
WID = {'narrow': -0.12, 'mid': 0.0, 'wide': 0.108}

rclpy.init()
n = Node('lb_drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
js, misc = {}, {'mode': '', 'lcmd': None, 'mode_n': 0}
def on_js(m):
    for i, nm in enumerate(m.name):
        js[nm] = (m.position[i], m.effort[i] if i < len(m.effort) else float('nan'))
n.create_subscription(JointState, '/joint_states', on_js, 50)
def on_mode(m):
    misc['mode'] = m.data; misc['mode_n'] += 1
n.create_subscription(String, '/corner_leveler/mode', on_mode, 10)
n.create_subscription(Float64MultiArray, '/lift_controller/commands', lambda m: misc.__setitem__('lcmd', list(m.data)), 20)
p_w = n.create_publisher(Float64, '/track_width_offset', 10)
p_l = n.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
p_v = n.create_publisher(Twist, '/cmd_vel', 10)
gz = GzNode(); lock = threading.Lock(); pose = {}
def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            with lock:
                pose.update(x=p.position.x, y=p.position.y, z=p.position.z,
                            roll=math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                            pitch=math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))), tw=time.time())
gz.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
now = lambda: n.get_clock().now().nanoseconds * 1e-9


def spin(sec, fn=None, vx=None):
    t0 = now(); w0 = time.time(); tw = Twist()
    if vx is not None:
        tw.linear.x = float(vx)
    while now() - t0 < sec and time.time() - w0 < 40 * sec + 30:
        if vx is not None:
            p_v.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
        if fn:
            fn()


def set_pose(x, y, z, roll=0.0):
    """teleport; roll (rad, about +x) places the robot on a C2 side slope (the board rises toward +y)"""
    req = Pose(); req.name = 'masqiller'
    req.position.x, req.position.y, req.position.z = x, y, z
    req.orientation.w, req.orientation.x = math.cos(roll / 2), math.sin(roll / 2)
    return gz.request(f'/world/{W}/set_pose', req, Pose, Boolean, 3000)[0]


def side_place(a_deg, clearance=0.010):
    """put the robot ON the C2 a-deg board at its midline: roll = slope, base_footprint (lift 0) on the contact plane
    plus a small clearance. -> (y, roll_rad)"""
    y0 = SIDE[a_deg][0]; p = math.radians(a_deg)
    set_pose(0.0, y0, BOARD_W / 2 * math.sin(p) + clearance, p)
    return y0, p


LEAN_K, LEAN_MARGIN = 0.32, 2.0                     # spring lean ~0.26-0.29 x slope (4.3 deg at 15, 5.3 at 20) + margin


def placement(y0, a_deg, t_tp):
    """placement check after the settle, BEFORE the leveller starts: poses received after the teleport (wall t_tp),
    on the lane (waits up to 30 s wall for one), averaged over 1 s; roll in [a - margin, a + LEAN_K a + margin]."""
    w0 = time.time()
    while time.time() - w0 < 30:
        with lock:
            p = dict(pose)
        if p.get('tw', 0) > t_tp + 0.2 and abs(p.get('y', 0) - y0) < 0.5:
            break
        spin(0.1, vx=0.0)
    else:
        print('PLACE FAILED: no fresh pose on the lane in 30 s wall', flush=True)
        return False, None, None
    Q = []; collect(1.0, 0.0, Q, every=0.05)
    Q = [q for q in Q if q['tw'] > t_tp + 0.2] or Q
    roll = sum(q['roll'] for q in Q) / len(Q); dy = sum(q['y'] for q in Q) / len(Q) - y0
    ok = a_deg - LEAN_MARGIN <= roll <= a_deg * (1 + LEAN_K) + LEAN_MARGIN and abs(dy) < 0.10
    print('PLACE', 'ok' if ok else 'FAILED', f"roll {roll:.1f} (slope {a_deg}, allowed {a_deg - LEAN_MARGIN:.1f}.."
          f"{a_deg * (1 + LEAN_K) + LEAN_MARGIN:.1f})", f"dy {dy:+.3f}", flush=True)
    return ok, round(roll, 2), round(dy, 3)


def guard_margin(roll, pitch, width, lift_mean):
    g = (math.sin(pitch), -math.sin(roll) * math.cos(pitch), -math.cos(roll) * math.cos(pitch))
    hy = 0.238 + width; h = 0.1749 + 0.42 * lift_mean; hx = 0.1403
    side_loss = 5.3 + (1.9 - 5.3) * (width + 0.12) / 0.12 if width < 0 else 1.9 + (1.4 - 1.9) * width / 0.108
    worst = 90.0
    for (nx, ny), d, loss in (((1, 0), hx, 3.5), ((-1, 0), hx, 3.5), ((0, 1), hy, side_loss), ((0, -1), hy, side_loss)):
        worst = min(worst, math.degrees(math.atan2(d, h)) - loss - math.degrees(math.atan2(g[0] * nx + g[1] * ny, -g[2])))
    return worst


def sample():
    with lock:
        p = dict(pose)
    s = [js.get(f'{c}_suspension_joint', (0, 0))[0] for c in C]
    lifts = [js.get(f'{c}_lift_joint', (0, 0))[0] for c in C]
    eff = [js.get(f'{c}_lift_joint', (0, float('nan')))[1] for c in C]
    w = js.get('width_left_joint', (0, 0))[0]
    ls = [max(0.0, K * (v - REF)) for v in s]
    return dict(t=now(), tw=p.get('tw', 0.0), x=p.get('x', 0), y=p.get('y', 0), z=p.get('z', 0), roll=math.degrees(p.get('roll', 0)),
                pitch=math.degrees(p.get('pitch', 0)), s=s, lifts=lifts, ls=ls, le=[abs(e) + M_BELOW * 9.81 for e in eff],
                margin=guard_margin(p.get('roll', 0), p.get('pitch', 0), w, sum(lifts) / 4), mode=misc['mode'],
                lcmd=misc['lcmd'])


def summary(S):
    if not S:
        return {}
    mn = [min(q['ls']) for q in S]; sp = [max(q['ls']) - min(q['ls']) for q in S]
    spe = [max(q['le']) - min(q['le']) for q in S]; mne = [min(q['le']) for q in S]
    ssp = [1e3 * (max(q['s']) - min(q['s'])) for q in S]
    r = lambda v: round(v, 2)
    return dict(n=len(S), min_load_mean=r(sum(mn) / len(mn)), min_load_min=r(min(mn)),
                load_spread_mean=r(sum(sp) / len(sp)), load_spread_max=r(max(sp)),
                effort_load_spread_mean=r(sum(spe) / len(spe)), effort_min_load_mean=r(sum(mne) / len(mne)),
                spring_spread_mm_mean=r(sum(ssp) / len(ssp)),
                roll_abs_mean=r(sum(abs(q['roll']) for q in S) / len(S)), roll_abs_max=r(max(abs(q['roll']) for q in S)),
                pitch_abs_mean=r(sum(abs(q['pitch']) for q in S) / len(S)), pitch_abs_max=r(max(abs(q['pitch']) for q in S)),
                margin_mean=r(sum(q['margin'] for q in S) / len(S)), margin_min=r(min(q['margin'] for q in S)),
                lifts_mm_end=[round(1e3 * v, 1) for v in S[-1]['lifts']], loads_end=[round(v, 1) for v in S[-1]['ls']],
                loads_effort_end=[round(v, 1) for v in S[-1]['le']])


def reversals(S, thr=0.0005):
    rev = 0
    for k in range(4):
        last_dir, last_v = 0, None
        for q in S:
            if q['lcmd'] is None:
                continue
            v = q['lcmd'][k]
            if last_v is None:
                last_v = v; continue
            d = v - last_v
            if abs(d) > thr:
                dr = 1 if d > 0 else -1
                if last_dir and dr != last_dir:
                    rev += 1
                last_dir, last_v = dr, v
    return rev


LEV = {'ok': True}


def start_leveller(params, tag, attempts=3):
    """start corner_leveler.py and wait until it publishes /corner_leveler/mode (proof it gets /joint_states and its
    output is seen); restart up to `attempts` times. LEV['ok'] False = no live leveller (the row is invalid)."""
    LEV['ok'] = True
    if params is None:
        return []
    logd = os.path.expanduser('~/swerve_metrics/research/load_balancing/sim/logs')
    args = ['ros2', 'run', 'masqiller_description', 'corner_leveler.py', '--ros-args', '-p', 'use_sim_time:=true']
    for q in params:
        args += ['-p', q]
    for k in range(1, attempts + 1):
        misc['mode'] = ''; misc['mode_n'] = 0
        pr = subprocess.Popen(args, stdout=open(f'{logd}/lev_{tag}_a{k}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        w0 = time.time()
        while time.time() - w0 < 30 and misc['mode_n'] < 5 and pr.poll() is None:
            spin(0.1, vx=0.0)
        if misc['mode_n'] >= 5:
            print(f'LEVELLER up ({tag}, attempt {k}, mode {misc["mode"]})', flush=True)
            return [pr]
        print(f'LEVELLER DEAD ({tag}, attempt {k}): {misc["mode_n"]} mode msgs in 30 s wall, rc {pr.poll()}', flush=True)
        stop([pr]); time.sleep(3.0)
    LEV['ok'] = False
    return []


def stop(procs):
    for p in procs:
        p.send_signal(2)
    for p in procs:
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()


def prepare(width):
    """staging spot on the flat floor: lifts 0, width set, then the caller teleports"""
    set_pose(-5.0, 0.0, 0.12); spin(2.0)
    for _ in range(60):
        p_w.publish(Float64(data=width)); p_l.publish(Float64MultiArray(data=[0.0] * 4)); spin(0.25, vx=0.0)
        if abs(js.get('width_left_joint', (0, 0))[0] - width) < 0.002 and all(abs(js.get(f'{c}_lift_joint', (0,))[0]) < 0.002 for c in C):
            break
    spin(1.0)
    # the width feed-forward leaves the modules at +-90 deg (held at zero speed): creep 2 mm/s to steer them to 0 deg
    spin(1.5, vx=0.002); spin(0.5, vx=0.0)


def collect(sec, vx, S, every=0.1):
    last = [-1.0]
    def f():
        if now() - last[0] >= every:
            last[0] = now(); S.append(sample())
    spin(sec, f, vx=vx)


def run(case, conf):
    tag = f'{case}_{conf}'
    rep = dict(case=case, config=conf)
    if case.startswith('side'):
        _, a, wn = case.split('_'); a = int(a)
        prepare(WID[wn]); t_tp = time.time(); y0, _ = side_place(a); spin(3.0)
        rep['placed'], rep['place_roll_deg'], rep['place_dy_m'] = placement(y0, a, t_tp)
        procs = start_leveller(CONF[conf], tag)
        R = []; collect(25.0, 0.0, R); rest = R[-20:]
        D = []; collect(12.0, 0.10, D)
        A = []; collect(8.0, 0.0, A)
        rep.update(rest=summary(rest), drive=summary(D), after=summary(A[-20:]), reversals_rest_drive=reversals(R + D + A),
                   drift_y_m=round(D[-1]['y'] - D[0]['y'], 3), travel_x_m=round(D[-1]['x'] - D[0]['x'], 3),
                   tipped=any(abs(q['roll']) > 60 for q in R + D + A))
        rep['drift_per_m'] = round(rep['drift_y_m'] / max(rep['travel_x_m'], 1e-3), 3)
    elif case.startswith('up'):
        a = int(case.split('_')[1]); y = UP[a]
        prepare(0.0); set_pose(0.0, y, 0.12); spin(1.0)
        procs = start_leveller(CONF[conf], tag)
        R = []; collect(8.0, 0.0, R)
        D = []; collect(16.0, 0.15, D)
        Hd = []; collect(5.0, 0.0, Hd)
        ca = math.cos(math.radians(a))
        prog = max(0.0, (D[-1]['x'] - 1.0) / ca)
        on_board = [q for q in D if q['x'] > 1.2]
        rep.update(progress_m=round(prog, 3), outcome='success' if prog >= 0.70 else ('slow' if D[-1]['x'] - D[-20]['x'] > 0.03 else 'stall'),
                   climb=summary(on_board), hold=summary(Hd), max_pitch=round(max(abs(q['pitch']) for q in D), 2),
                   reversals=reversals(R + D + Hd))
        B = []; collect(10.0, -0.15, B); spin(2.0, vx=0.0)
    elif case == 'pit':
        prepare(0.0); set_pose(0.86, -27.5, 0.195); spin(1.0)
        procs = start_leveller(CONF[conf], tag)
        R = []; collect(30.0, 0.0, R)
        rep.update(rest=summary(R[-20:]), reversals=reversals(R), fl_spring_mm=round(1e3 * R[-1]['s'][0], 2))
    elif case.startswith('trac'):
        lane = case.split('_')[1]
        prepare(0.0)
        if lane == 'flat':
            set_pose(0.0, 0.0, 0.12)
        else:
            side_place(15)
        spin(1.0)
        params = (CONF[conf] or []) + ['traction_mode:=true', 'traction_hold_s:=1.0'] if conf != 'off' else None
        procs = start_leveller(params, tag)
        pub_ws = n.create_publisher(String, '/terrain/wheel_states', 10)
        T = []
        def f():
            t = now() - t0
            st = ['SLIPPING' if 15.0 <= t < 30.0 else 'OK', 'OK', 'OK', 'OK']
            pub_ws.publish(String(data=json.dumps(dict(states=st, wheels=[dict(slip=0.6 if s == 'SLIPPING' else 0.0) for s in st]))))
            if not T or now() - T[-1]['t'] >= 0.1:
                T.append(sample())
        t0 = now(); spin(45.0, f, vx=0.0)
        seg = lambda a, b: [q for q in T if a <= q['t'] - t0 < b]
        rep.update(before=summary(seg(10, 15)), during=summary(seg(25, 30)), after=summary(seg(40, 45)),
                   fl_load=[(round(q['t'] - t0, 1), round(q['ls'][0], 1)) for q in T[::10]], reversals=reversals(T))
        n.destroy_publisher(pub_ws)
    elif case == 'rocks':
        prepare(0.0); set_pose(0.0, -30.0, 0.12); spin(1.0)
        procs = start_leveller(CONF[conf], tag)
        R = []; collect(5.0, 0.0, R)
        D = []; collect(40.0, 0.10, D)
        A = []; collect(5.0, 0.0, A)
        rep.update(drive=summary(D), after=summary(A), reversals=reversals(R + D + A),
                   travel_x_m=round(D[-1]['x'] - D[0]['x'], 3), end_x=round(D[-1]['x'], 3))
    QS = (locals().get('R') or []) + (locals().get('D') or []) + (locals().get('T') or [])
    rep['modes'] = sorted({q['mode'] for q in QS if q['mode']})
    rep['mode_counts'] = {m: sum(1 for q in QS if q['mode'] == m) for m in rep['modes']}
    rep['leveller_ok'] = LEV['ok'] if CONF.get(conf) is not None else None
    if CONF.get(conf) is not None and not LEV['ok']:
        rep['invalid'] = 'corner_leveler never published /corner_leveler/mode (3 attempts)'
    stop(procs)
    p_l.publish(Float64MultiArray(data=[0.0] * 4)); spin(1.0)
    return rep


w0 = time.time()
while (not js or not pose or n.count_subscribers('/cmd_vel') == 0) and time.time() - w0 < 120:
    rclpy.spin_once(n, timeout_sec=0.05)
spin(3.0)
allr = json.load(open(OUT)) if os.path.exists(OUT) else {}
RUNS = [tuple(x.split('|')) for x in os.environ.get('RUNS', '').split(',') if x] or [(c, cf) for c in CASES for cf in CONFIGS]
for c, cf in RUNS:
    r = run(c, cf)
    allr[f'{c}|{cf}'] = r
    with open(OUT, 'w') as fh:
        json.dump(allr, fh, indent=1)
    print('REPORT', json.dumps(r), flush=True)
print('DONE', flush=True)
# 11 Dec: no interpreter teardown. drive2 printed DONE with all 11 REPORTs and the json written, then segfaulted at
# exit (rc 139, gz.transport pose subscription torn down under rclpy), the same exit-time crash as reconfig
# eval_mixed (rc 134). Results are flushed above, so skip the teardown.
os._exit(0)
