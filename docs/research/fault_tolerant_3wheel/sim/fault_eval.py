#!/usr/bin/env python3
"""3-wheel fault-tolerance evaluation in fault3w.sdf (one sim, every case; robot teleported between tests).

Env: CASES  comma list of mode/ctrl, mode in healthy | free | locked | stuck, ctrl in aware | naive
            (default: healthy/aware,free/aware,locked/aware,stuck/aware,free/naive,locked/naive,stuck/naive)
     TESTS  square,fig8,top,spin,slope (default all)   SLOPES 2,4,6,8,10   OUT results json (resumable)
Fault wheel: free / locked -> front_left drive; stuck -> front_right steering stuck at STUCK_ANGLE (0.35 rad).
aware = fault_detector.py enabled (it sets /fault/failed_wheels -> driver + odometry fault_mode aware);
naive = detector disabled, so the driver keeps the healthy 4-wheel allocation.
Ground truth from gz /world/fault3w/pose/info. Path tests: pure-pursuit path follower (lookahead 0.25 m, 0.25 m/s)
issuing body-frame (vx, vy) and a heading hold (k 1.5), except stuck/aware which releases the heading (a fault-aware
planner lets the body yaw so the stuck module can roll along its angle); the fault is injected 3 s into the path.
"""
import json
import math
import os
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Empty, String
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V

W = os.environ.get('WORLD', 'fault3w')
OUT = os.environ.get('OUT', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fault_eval.json'))
CASES = [c.split('/') for c in os.environ.get(
    'CASES', 'healthy/aware,free/aware,locked/aware,stuck/aware,free/naive,locked/naive,stuck/naive').split(',')]
TESTS = os.environ.get('TESTS', 'square,fig8,top,spin,slope').split(',')
SLOPES = [int(v) for v in os.environ.get('SLOPES', '2,4,6,8,10').split(',')]
RAMP_Y = {2: 6.0, 4: 8.0, 6: 10.0, 8: 12.0, 10: 14.0}
STUCK_ANGLE = float(os.environ.get('STUCK_ANGLE', '0.35'))
FAULT = {'free': 'front_left:free', 'locked': 'front_left:locked', 'stuck': f'front_right:steer_stuck:{STUCK_ANGLE}'}
V_REF, LOOK = 0.25, 0.25

rclpy.init()
n = Node('fault_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
p_cmd = n.create_publisher(Twist, '/cmd_vel', 10)
p_inj = n.create_publisher(String, '/fault_injector/command', 10)
p_rst = n.create_publisher(Empty, '/fault_detector/reset', 10)
p_en = n.create_publisher(Bool, '/fault_detector/enable', 10)
S = dict(failed='', events=[], inj={}, odom=None, motor=None)
n.create_subscription(String, '/fault/failed_wheels', lambda m: S.__setitem__('failed', m.data), 10)
n.create_subscription(String, '/fault_detector/events', lambda m: S['events'].append(json.loads(m.data)), 10)
n.create_subscription(String, '/fault_injector/state', lambda m: S.__setitem__('inj', json.loads(m.data)), 10)
n.create_subscription(Odometry, '/odom', lambda m: S.__setitem__('odom', (
    m.pose.pose.position.x, m.pose.pose.position.y,
    2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 20)
n.create_subscription(String, '/motor_model/state', lambda m: S.__setitem__('motor', json.loads(m.data)), 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731

gz = GzNode()
GT = {}
lock = threading.Lock()


def on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            q = p.orientation
            with lock:
                GT.update(x=p.position.x, y=p.position.y, z=p.position.z,
                          yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                          pitch=math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))


gz.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)


def gt():
    with lock:
        return dict(GT)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def spin(s, cmd=(0.0, 0.0, 0.0)):
    t0 = now()
    while now() - t0 < s:
        tw = Twist(); tw.linear.x, tw.linear.y, tw.angular.z = map(float, cmd)
        p_cmd.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)


def teleport(x, y, yaw=0.0, z=0.03):
    spin(1.0)
    q = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
         f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                    'gz.msgs.Boolean', '--timeout', '3000', '--req', q], capture_output=True)
    spin(3.0)


def set_case(mode, ctrl):
    p_inj.publish(String(data='clear'))
    p_en.publish(Bool(data=(ctrl == 'aware')))
    p_rst.publish(Empty())
    spin(0.5)
    S['events'].clear()


def inject(mode):
    if mode != 'healthy':
        p_inj.publish(String(data=FAULT[mode]))
        spin(0.05)


def fault_t0():
    f = S['inj'].get('faults', {})
    return min((v['t0'] for v in f.values()), default=None)


# ------------------------------------------------------------------ paths
def square(side=1.5):
    pts = []
    corners = [(0, 0), (side, 0), (side, side), (0, side), (0, 0)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        k = int(math.hypot(bx - ax, by - ay) / 0.01)
        pts += [(ax + (bx - ax) * i / k, ay + (by - ay) * i / k) for i in range(k)]
    return pts + [corners[-1]]


def fig8(R=0.75):
    pts = []
    k = int(2 * math.pi * R / 0.01)
    for i in range(k):                     # right lobe, counter-clockwise from the crossing at the origin
        a = -math.pi + 2 * math.pi * i / k
        pts.append((R + R * math.cos(a), R * math.sin(a)))
    for i in range(k + 1):                 # left lobe, clockwise
        a = 2 * math.pi * i / k
        pts.append((-R + R * math.cos(a), -R * math.sin(a)))
    return pts


def follow(path, origin, mode, ctrl, t_fault=3.0, timeout=150.0, heading_hold=True, v_ref=V_REF):
    ox, oy = origin
    P = [(x + ox, y + oy) for x, y in path]
    cum = [0.0]
    for a, b in zip(P, P[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]
    g0 = gt(); yaw_ref = g0['yaw']; o0 = S['odom']
    t0 = now(); idx = 0; log = []; injected = mode == 'healthy'
    while now() - t0 < timeout:
        g = gt()
        if not injected and now() - t0 >= t_fault:
            inject(mode); injected = True
        lo, hi = max(0, idx - 20), min(len(P), idx + 120)
        j = min(range(lo, hi), key=lambda k: (P[k][0] - g['x']) ** 2 + (P[k][1] - g['y']) ** 2)
        idx = max(idx, j)
        ect = math.hypot(P[j][0] - g['x'], P[j][1] - g['y'])
        log.append((round(now() - t0, 3), round(ect, 4), round(g['x'], 4), round(g['y'], 4), round(g['yaw'], 4)))
        if cum[idx] >= total - 0.03:
            break
        k = idx
        while k < len(P) - 1 and cum[k] - cum[idx] < LOOK:
            k += 1
        dx, dy = P[k][0] - g['x'], P[k][1] - g['y']
        d = math.hypot(dx, dy) or 1e-6
        v = min(v_ref, max(0.05, (total - cum[idx]) * 1.5)) if total - cum[idx] < 0.2 else v_ref
        wx, wy = v * dx / d, v * dy / d
        c, s = math.cos(g['yaw']), math.sin(g['yaw'])
        wz = max(-1.0, min(1.0, 1.5 * wrap(yaw_ref - g['yaw']))) if heading_hold else 0.0
        tw = Twist(); tw.linear.x, tw.linear.y, tw.angular.z = c * wx + s * wy, -s * wx + c * wy, wz
        p_cmd.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
    spin(1.5)
    g1 = gt(); o1 = S['odom']
    done = cum[idx] >= total - 0.03
    e = [r[1] for r in log]
    res = dict(completed=done, progress_m=round(cum[idx], 3), length_m=round(total, 3), time_s=round(log[-1][0], 2),
               ect_rms_m=round(math.sqrt(sum(x * x for x in e) / len(e)), 4), ect_max_m=round(max(e), 4),
               yaw_change_deg=round(math.degrees(wrap(g1['yaw'] - g0['yaw'])), 1))
    if mode != 'healthy':
        tf_rel = t_fault
        after = [r for r in log if r[0] >= tf_rel]
        ea = [r[1] for r in after]
        res['ect_rms_after_fault_m'] = round(math.sqrt(sum(x * x for x in ea) / len(ea)), 4) if ea else None
        res['ect_max_after_fault_m'] = round(max(ea), 4) if ea else None
        # recovery: from the fault until the cross-track error stays < 0.05 m for 1 s (0 if it never left)
        thr, t_rec, bad_since = 0.05, None, None
        if ea and max(ea) < thr:
            t_rec = 0.0
        else:
            last_bad = max((r[0] for r in after if r[1] >= thr), default=None)
            if last_bad is not None and log[-1][0] - last_bad >= 1.0:
                t_rec = round(last_bad - tf_rel, 2)
        res['recovery_s'] = t_rec
    if o0 and o1:
        # odometry vs ground truth displacement, both in the start frame
        def rel(a, b, yaw):
            dx, dy = b[0] - a[0], b[1] - a[1]
            return (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy)
        go = rel((g0['x'], g0['y']), (g1['x'], g1['y']), g0['yaw'])
        oo = rel(o0, o1, o0[2])
        res['odom_err_m'] = round(math.hypot(go[0] - oo[0], go[1] - oo[1]), 4)
        res['odom_yaw_err_deg'] = round(math.degrees(wrap((o1[2] - o0[2]) - (g1['yaw'] - g0['yaw']))), 1)
    res['trace'] = log[::5]
    return res


def detection():
    tf = fault_t0()
    ev = [e for e in S['events']]
    if tf is None:
        return dict(detected=bool(ev), events=ev)
    first = min(ev, key=lambda e: e['t']) if ev else None
    return dict(fault_t0=tf, detected=first is not None,
                latency_s=None if first is None else round(first['t'] - tf, 3),
                verdict=None if first is None else f"{first['wheel']}:{first['mode']}", failed_wheels=S['failed'])


def straight(mode, ctrl, cmd, secs=6.0):
    teleport(0.0, 0.0)
    inject(mode)
    g0 = gt(); t0 = now(); log = []
    while now() - t0 < secs:
        tw = Twist(); tw.linear.x, tw.linear.y, tw.angular.z = cmd
        p_cmd.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.02)
        g = gt(); log.append((now() - t0, g['x'], g['y'], g['yaw']))
    spin(2.0)
    tail = [r for r in log if r[0] >= secs - 2.0]
    (ta, xa, ya, ra), (tb, xb, yb, rb) = tail[0], tail[-1]
    dt = max(tb - ta, 1e-3)
    yaws = [r[3] for r in tail]
    dyaw = sum(wrap(b - a) for a, b in zip(yaws, yaws[1:]))
    return dict(speed_mps=round(math.hypot(xb - xa, yb - ya) / dt, 3), yaw_rate=round(dyaw / dt, 3),
                drift_m=round(math.hypot(log[-1][1] - g0['x'], log[-1][2] - g0['y']), 3),
                yaw_change_deg=round(math.degrees(wrap(log[-1][3] - g0['yaw'])), 1))


def slope(mode, ctrl, a):
    y = RAMP_Y[a]
    teleport(0.0, y)
    inject(mode)
    path = [(i * 0.01, 0.0) for i in range(351)]          # 3.5 m along +x: 1 m run-up, 2.5 m ramp
    r = follow(path, (0.0, y), mode, ctrl, t_fault=0.0, timeout=25.0, heading_hold=not (mode == 'stuck' and ctrl == 'aware'),
               v_ref=0.3)
    g = gt()
    prog = max(0.0, (g['x'] - 1.0) / math.cos(math.radians(a)))
    tr = r['trace']
    v_end = None
    if len(tr) > 12:
        (t1, _, x1, _, _), (t2, _, x2, _, _) = tr[-12], tr[-1]
        v_end = (x2 - x1) / max(t2 - t1, 1e-3) / math.cos(math.radians(a))
    teleport(0.0, y)                                        # back to the run-up (no rolling back off the ramp)
    out = 'success' if prog >= 1.5 else ('slow' if v_end and v_end > 0.03 else 'stall')
    return dict(progress_m=round(prog, 3), v_end_mps=None if v_end is None else round(v_end, 3), outcome=out,
                ect_max_m=r['ect_max_m'], time_s=r['time_s'])


def main():
    res = json.load(open(OUT)) if os.path.exists(OUT) else {}
    end = time.time() + 120
    while (n.count_subscribers('/cmd_vel') == 0 or not GT or now() < 1.0) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    print('ready', gt(), flush=True)
    for mode, ctrl in CASES:
        key = f'{mode}/{ctrl}'
        R = res.setdefault(key, {})
        for test in TESTS:
            if test in R:
                continue
            set_case(mode, ctrl)
            hold = not (mode == 'stuck' and ctrl == 'aware')
            if test == 'square':
                teleport(0.0, 0.0)
                r = follow(square(), (0.0, 0.0), mode, ctrl, heading_hold=hold)
            elif test == 'fig8':
                teleport(0.0, 0.0, yaw=0.0)
                r = follow(fig8(), (0.0, 0.0), mode, ctrl, heading_hold=hold)
            elif test == 'top':
                r = straight(mode, ctrl, (0.8, 0.0, 0.0))
            elif test == 'spin':
                r = straight(mode, ctrl, (0.0, 0.0, 1.0))
            elif test == 'slope':
                r = {}
                for a in SLOPES:
                    set_case(mode, ctrl)
                    r[str(a)] = slope(mode, ctrl, a)
                    r[str(a)]['detection'] = detection()
                    print(f'  {key} slope {a}: {json.dumps(r[str(a)])}', flush=True)
                ok = [a for a in SLOPES if r[str(a)]['outcome'] in ('success', 'slow')]
                r['max_slope_deg'] = max(ok) if ok else 0
            if test != 'slope':
                r['detection'] = detection()
            R[test] = r
            json.dump(res, open(OUT, 'w'), indent=1)
            print(f'{key} {test}: ' + json.dumps({k: v for k, v in r.items() if k != 'trace'}), flush=True)
    p_inj.publish(String(data='clear'))
    spin(0.5)
    print('REPORT ' + json.dumps({k: {t: {kk: vv for kk, vv in v.items() if kk != 'trace'} if isinstance(v, dict) else v
                                       for t, v in R.items()} for k, R in res.items()}))


if __name__ == '__main__':
    main()
