#!/usr/bin/env python3
"""Sim check of the stability_guard dynamic limits (load-balancing study, ANALYSIS.md sec. 5), validation_courses.

Launch (by run_dyn.sh): motor_model:=true leveler:=true leveler_profile:=load_balance stability_guard:=false.
This script runs its OWN stability_guard.py per config, remapped so it sits between the test and the driver:
  test -> /cmd_vel_req -> guard -> /cmd_vel -> swerve_driver     (width goes straight to /track_width_offset)
Configs: off = guard defaults (dynamic limits off); on = entry_speed_cap 0.15, spin_lean_mode cap, lat_accel_max 0.36.
Narrow track (-0.12 -> 236 mm contact track) throughout.
Cases (env CASES):
  entry_20  start on the floor below the C2 20 deg board (y 18.85), crab vy 0.3 m/s up onto it until the centre is at
            y 19.95, hold 10 s. Commanded vs guard-out vs actual speed, guard margin + lb-formula margin vs time.
  spin_15   levelled on the C2 15 deg board (25 s settle), request wz 1.0 until the yaw has turned 180 deg (or 25 s).
  arc_15    levelled on the 15 deg board (y 17.75), request vx 0.3, wz -1.2 (R 0.25 m, a_y 0.36) for a quarter turn
            (or 25 s, or the centre reaches y 17.1), hold 8 s.
Prints REPORT lines, json to OUT (resumable), traces in OUT_TRACE.
"""
import json, math, os, subprocess, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

W = os.environ.get('WORLD', 'validation_courses')
D = os.path.expanduser('~/swerve_metrics/masqiller_tests/stab101')
OUT = os.environ.get('OUT', f'{D}/dyn_limits.json')
OUT_TRACE = os.environ.get('OUT_TRACE', f'{D}/dyn_limits_trace.json')
C = ['front_left', 'front_right', 'rear_left', 'rear_right']
CASES = os.environ.get('CASES', 'entry_20,spin_15,arc_15').split(',')
CONFIGS = os.environ.get('CONFIGS', 'off,on').split(',')
DYN = ['entry_speed_cap:=0.15', 'spin_lean_mode:=cap', 'lat_accel_max:=0.36']
WIDTH = -0.12

rclpy.init()
n = Node('dyn_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
js, g = {}, {'margin': None, 'state': '', 'out': (0.0, 0.0, 0.0), 'odom': (0.0, 0.0, 0.0), 'lcmd': None}
def on_js(m):
    for i, nm in enumerate(m.name):
        js[nm] = m.position[i]
n.create_subscription(JointState, '/joint_states', on_js, 50)
n.create_subscription(Float64, '/stability/margin_deg', lambda m: g.__setitem__('margin', m.data), 10)
n.create_subscription(String, '/stability/state', lambda m: g.__setitem__('state', m.data), 10)
n.create_subscription(Twist, '/cmd_vel', lambda m: g.__setitem__('out', (m.linear.x, m.linear.y, m.angular.z)), 20)
n.create_subscription(Odometry, '/odom', lambda m: g.__setitem__(
    'odom', (m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z)), 20)
n.create_subscription(Float64MultiArray, '/lift_controller/commands', lambda m: g.__setitem__('lcmd', list(m.data)), 20)
p_w = n.create_publisher(Float64, '/track_width_offset', 10)
p_v = n.create_publisher(Twist, '/cmd_vel_req', 10)
gz = GzNode(); lock = threading.Lock(); pose = {}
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
now = lambda: n.get_clock().now().nanoseconds * 1e-9


def spin(sec, fn=None, cmd=None):
    t0 = now(); w0 = time.time(); tw = Twist()
    if cmd is not None:
        tw.linear.x, tw.linear.y, tw.angular.z = (float(c) for c in cmd)
    while now() - t0 < sec and time.time() - w0 < 40 * sec + 30:
        if cmd is not None:
            p_v.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
        if fn and fn():
            return


def set_pose(x, y, z, yaw=0.0, roll=0.0):
    """teleport; roll (rad, about +x) lays the robot parallel to a C2 side board (rises toward +y).
    Was level-only: a level drop onto the 15 deg board tipped the robot (rest roll 104 deg, run 15:49 invalid)."""
    req = Pose(); req.name = 'masqiller'
    req.position.x, req.position.y, req.position.z = x, y, z
    cr, sr, cy, sy = math.cos(roll / 2), math.sin(roll / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    req.orientation.w, req.orientation.x = cr * cy, sr * cy
    req.orientation.y, req.orientation.z = sr * sy, cr * sy
    return gz.request(f'/world/{W}/set_pose', req, Pose, Boolean, 3000)[0]


def lb_margin(roll, pitch, width, lift_mean):
    """the load-balancing study's guard-style formula (lb_drive_test.py guard_margin), ground-truth attitude"""
    gv = (math.sin(pitch), -math.sin(roll) * math.cos(pitch), -math.cos(roll) * math.cos(pitch))
    hy = 0.238 + width; h = 0.1749 + 0.42 * lift_mean; hx = 0.1403
    side_loss = 5.3 + (1.9 - 5.3) * (width + 0.12) / 0.12 if width < 0 else 1.9 + (1.4 - 1.9) * width / 0.108
    worst = 90.0
    for (nx, ny), d, loss in (((1, 0), hx, 3.5), ((-1, 0), hx, 3.5), ((0, 1), hy, side_loss), ((0, -1), hy, side_loss)):
        worst = min(worst, math.degrees(math.atan2(d, h)) - loss - math.degrees(math.atan2(gv[0] * nx + gv[1] * ny, -gv[2])))
    return worst


def sample(req):
    with lock:
        p = dict(pose)
    lifts = [js.get(f'{c}_lift_joint', 0.0) for c in C]
    w = js.get('width_left_joint', 0.0)
    o = g['odom']
    return dict(t=round(now(), 3), x=round(p.get('x', 0), 4), y=round(p.get('y', 0), 4),
                roll=round(math.degrees(p.get('roll', 0)), 2), pitch=round(math.degrees(p.get('pitch', 0)), 2),
                yaw=p.get('yaw', 0.0), req=list(req), out=[round(v, 4) for v in g['out']],
                odom=[round(v, 4) for v in o], v=round(math.hypot(o[0], o[1]), 4),
                ay=round(math.hypot(o[0], o[1]) * o[2], 4),
                gmargin=None if g['margin'] is None else round(g['margin'], 2),
                lbmargin=round(lb_margin(p.get('roll', 0), p.get('pitch', 0), w, sum(lifts) / 4), 2),
                state=g['state'], lifts=[round(1e3 * v, 1) for v in lifts],
                lerr=None if g['lcmd'] is None else round(1e3 * max(abs(a - b) for a, b in zip(lifts, g['lcmd'])), 1))


def start_guard(conf, tag):
    args = ['ros2', 'run', 'masqiller_description', 'stability_guard.py', '--ros-args', '-p', 'use_sim_time:=true',
            '-r', '/cmd_vel:=/cmd_vel_req', '-r', '/cmd_vel_safe:=/cmd_vel',
            '-r', '/track_width_offset:=/guard_width_in', '-r', '/track_width_offset_safe:=/guard_width_out']
    for q in (DYN if conf == 'on' else []):
        args += ['-p', q]
    log = f'{D}/logs/guard_{tag}.log'
    pr = subprocess.Popen(args, stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    g['margin'] = None
    w0 = time.time()
    while time.time() - w0 < 60:
        rclpy.spin_once(n, timeout_sec=0.05)
        if g['margin'] is not None and 'URDF limits' in open(log).read():
            break
    print(f'guard {conf} up after {time.time() - w0:.1f}s; urdf={"URDF limits" in open(log).read()}', flush=True)
    return pr


def stop_guard(pr):
    pr.send_signal(2)
    try:
        pr.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pr.kill()


def prepare():
    """flat floor staging spot: narrow track, no motion"""
    set_pose(-5.0, 0.0, 0.12); spin(2.0)
    for _ in range(80):
        p_w.publish(Float64(data=WIDTH)); spin(0.25, cmd=(0, 0, 0))
        if abs(js.get('width_left_joint', 0.0) - WIDTH) < 0.002:
            break
    spin(1.0, cmd=(0, 0, 0))


def collect(sec, req, S, stop=None, every=0.05):
    last = [-1.0]
    def f():
        if now() - last[0] >= every:
            last[0] = now(); S.append(sample(req))
            return bool(stop and stop(S[-1]))
        return False
    spin(sec, f, cmd=req)


def unwrap_turn(S):
    tot, prev = 0.0, None
    for q in S:
        if prev is not None:
            tot += math.atan2(math.sin(q['yaw'] - prev), math.cos(q['yaw'] - prev))
        prev = q['yaw']
    return tot


def stats(S, key):
    v = [q[key] for q in S if q[key] is not None]
    return dict(min=round(min(v), 2), mean=round(sum(v) / len(v), 2)) if v else {}


def run(case, conf):
    tag = f'{case}_{conf}'
    prepare()
    pr = start_guard(conf, tag)
    rep = dict(case=case, config=conf)
    if case == 'entry_20':
        set_pose(0.85, 18.85, 0.12); spin(4.0, cmd=(0, 0, 0))
        S0 = []; collect(2.0, (0, 0, 0), S0)
        E = []; collect(20.0, (0, 0.3, 0), E, stop=lambda q: q['y'] >= 19.95)
        H = []; collect(10.0, (0, 0, 0), H)
        on = [q for q in E if q['y'] > 19.30]                       # from the first wheel contact on
        allq = E + H
        t_in = next((q['t'] for q in E if abs(q['roll']) > 2.0), E[0]['t'])
        rep.update(entry_time_s=round(E[-1]['t'] - t_in, 2), reached=E[-1]['y'] >= 19.95,
                   v_req=0.3, v_out_mean_on_board=round(sum(abs(q['out'][1]) for q in on) / max(len(on), 1), 3),
                   v_out_max_on_board=round(max((abs(q['out'][1]) for q in on), default=0), 3),
                   v_act_mean_on_board=round(sum(q['v'] for q in on) / max(len(on), 1), 3),
                   v_act_max=round(max(q['v'] for q in E), 3),
                   gmargin=stats(allq, 'gmargin'), lbmargin=stats(allq, 'lbmargin'),
                   gmargin_final=H[-1]['gmargin'], lbmargin_final=H[-1]['lbmargin'],
                   t_gmargin_below_10_s=round(0.05 * sum(1 for q in allq if q['gmargin'] is not None and q['gmargin'] < 10), 2),
                   t_lbmargin_below_10_s=round(0.05 * sum(1 for q in allq if q['lbmargin'] < 10), 2),
                   roll_max=round(max(abs(q['roll']) for q in allq), 2),
                   states=sorted({q['state'] for q in allq}), tipped=any(abs(q['roll']) > 60 for q in allq))
        trace = S0 + E + H
    else:
        y = 17.5 if case == 'spin_15' else 17.75
        a15 = math.radians(15)
        # base_footprint on the board's contact plane (midline height 0.61 sin15 = 0.158 m) + 10 mm, rolled to the slope
        set_pose(0.85, y, 0.61 * math.sin(a15) + (y - 17.5) * math.tan(a15) + 0.010, roll=a15)
        R = []; collect(25.0, (0, 0, 0), R)
        rr = abs(R[-1]['roll'])
        rep['placed_ok'] = bool(rr <= 25.0 and abs(R[-1]['y'] - y) < 0.15)   # not tipped, still on the board (leveller may take roll to ~0)
        if not rep['placed_ok']:
            print(f'PLACE FAILED {case}: rest roll {rr:.1f} deg', flush=True)
        if case == 'spin_15':
            req = (0, 0, 1.0)
            stop = lambda q: abs(unwrap_turn(M)) >= math.pi or abs(q['roll']) > 60
        else:
            req = (0.3, 0, -1.2)
            stop = lambda q: abs(unwrap_turn(M)) >= math.pi / 2 or q['y'] < 17.1 or abs(q['roll']) > 60
        M = []; collect(25.0, req, M, stop=stop)
        H = []; collect(8.0, (0, 0, 0), H)
        allq = M + H
        turn = unwrap_turn(M)
        rep.update(rest_gmargin=R[-1]['gmargin'], rest_lbmargin=R[-1]['lbmargin'], rest_roll=R[-1]['roll'],
                   rest_lifts=R[-1]['lifts'], turn_deg=round(math.degrees(turn), 1), move_time_s=round(M[-1]['t'] - M[0]['t'], 2),
                   wz_req=req[2], wz_out_mean=round(sum(abs(q['out'][2]) for q in M) / len(M), 3),
                   wz_out_max=round(max(abs(q['out'][2]) for q in M), 3),
                   v_out_mean=round(sum(math.hypot(q['out'][0], q['out'][1]) for q in M) / len(M), 3),
                   wz_act_mean=round(abs(turn) / max(M[-1]['t'] - M[0]['t'], 1e-3), 3),
                   ay_abs_max=round(max(abs(q['ay']) for q in M), 3),
                   ay_abs_mean=round(sum(abs(q['ay']) for q in M) / len(M), 3),
                   gmargin=stats(allq, 'gmargin'), lbmargin=stats(allq, 'lbmargin'),
                   roll_max=round(max(abs(q['roll']) for q in allq), 2), pitch_max=round(max(abs(q['pitch']) for q in allq), 2),
                   y_end=round(M[-1]['y'], 3), states=sorted({q['state'] for q in allq}),
                   tipped=any(abs(q['roll']) > 60 or abs(q['pitch']) > 60 for q in allq))
        trace = R[-40:] + M + H
    stop_guard(pr)
    spin(1.0, cmd=(0, 0, 0))
    return rep, trace


w0 = time.time()
while (not js or not pose or n.count_subscribers('/cmd_vel') == 0) and time.time() - w0 < 120:
    rclpy.spin_once(n, timeout_sec=0.05)
spin(3.0)
allr = json.load(open(OUT)) if os.path.exists(OUT) else {}
tr = json.load(open(OUT_TRACE)) if os.path.exists(OUT_TRACE) else {}
for c in CASES:
    for cf in CONFIGS:
        if f'{c}|{cf}' in allr:
            continue
        r, t = run(c, cf)
        allr[f'{c}|{cf}'] = r; tr[f'{c}|{cf}'] = t
        json.dump(allr, open(OUT, 'w'), indent=1)
        json.dump(tr, open(OUT_TRACE, 'w'))
        print('REPORT', json.dumps(r), flush=True)
print('DONE')
