#!/usr/bin/env python3
"""explain_window.py: window "Masqiller: shortcoming now" / "Masqiller: feature now" for the demos (display only).
Driven by /demo/explain (std_msgs/String JSON from demo_reconf.py):
  {"kind": "shortcoming"|"feature", "k": 3, "N": 7, "name": "...", "what": ["line", "line"], "watch": "...",
   "focus": ["rtf", "label", "vo", "motor", "policy", "shape", "tof"], "list": [["name", shown(bool)], ...], "listed": ["..."]}
Live evidence comes from the robot's own topics; the visual-odometry status from the vision panel (/demo/vo)."""
import json, math, os, sys, time
import cv2, numpy as np, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
KIND = os.environ.get('EXPLAIN_KIND', 'shortcoming'); NAME = f'Masqiller: {KIND} now'
W, H = 960, 470; F = cv2.FONT_HERSHEY_SIMPLEX; BG, FG, DIM, HI, OK, WARN = (24, 22, 20), (235, 235, 235), (140, 140, 140), (60, 220, 255), (110, 210, 120), (80, 80, 240)


class Win(Node):
    def __init__(s):
        super().__init__('explain_window'); s.v = {}; s.t = {}; s.sim0 = s.wall0 = None; s.rtf = None
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for k, T, tp, qq in (('ex', String, '/demo/explain', q), ('vo', String, '/demo/vo', 5), ('rc', String, '/reconfig/status', 5),
                             ('mm', String, '/motor_model/state', 5), ('cmd', Twist, '/cmd_vel', 10), ('odom', Odometry, '/odom_gt', qos_profile_sensor_data),
                             ('js', JointState, '/joint_states', qos_profile_sensor_data), ('tofl', LaserScan, '/tof/bl_obstacle', qos_profile_sensor_data),
                             ('tofr', LaserScan, '/tof/br_obstacle', qos_profile_sensor_data), ('ws', String, '/terrain/wheel_states', 5)):
            s.create_subscription(T, tp, lambda m, k=k: (s.v.__setitem__(k, m), s.t.__setitem__(k, time.time())), qq)
        try:
            from vision_msgs.msg import Classification
            s.create_subscription(Classification, '/perception/terrain_ahead', lambda m: (s.v.__setitem__('lab', m), s.t.__setitem__('lab', time.time())), 5)
        except ImportError:
            pass

    def g(s, k):
        return s.v.get(k) if time.time() - s.t.get(k, 0) < 5 else None

    def evidence(s):
        E = {}
        now = s.get_clock().now().nanoseconds * 1e-9
        if s.sim0 is None or time.time() - s.wall0 > 4:
            if s.sim0 is not None and now > s.sim0:
                s.rtf = (now - s.sim0) / (time.time() - s.wall0)
            s.sim0, s.wall0 = now, time.time()
        E['rtf'] = f'sim speed {s.rtf:.2f} x real time  (1 s of robot motion takes {1 / s.rtf:.0f} s on screen)' if s.rtf else 'sim speed: measuring...'
        lab = s.g('lab')
        if lab and lab.results:
            b = max(lab.results, key=lambda r: r.score); E['label'] = f'terrain label ahead: {b.class_id} ({100 * b.score:.0f} % sure)   - the floor is plain grey'
        vo = s.g('vo')
        if vo:
            d = json.loads(vo.data); E['vo'] = f'visual odometry: {"OK " + str(d.get("speed")) + " m/s" if d.get("ok") else "NO ESTIMATE (" + str(d.get("why")) + ")"}, {d.get("n", 0)} tracked points'
        c, o, mm = s.g('cmd'), s.g('odom'), s.g('mm')
        if c and o:
            E['motor'] = f'commanded {math.hypot(c.linear.x, c.linear.y):.2f} m/s, moving {math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y):.2f} m/s'
        if mm:
            d = json.loads(mm.data); E['motor'] = E.get('motor', '') + f'   motor current {np.mean(d["i_motor"]):.2f} A, at torque limit: {sum(d.get("limited", []))}/4'
        rc = s.g('rc')
        if rc:
            d = json.loads(rc.data)
            E['policy'] = f'policy: target width {476 + 2000 * d["width"]:.0f} mm, lift {1000 * d["height"]:.0f} mm, speed limit {d["speed_limit"]:.2f}; sees: {",".join(d["reasons"]) or "-"}; flags: {",".join(d["flags"]) or "-"}'
        js = s.g('js')
        if js:
            j = dict(zip(js.name, js.position)); w = 1000 * (0.476 + j.get('width_left_joint', 0) + j.get('width_right_joint', 0))
            E['shape'] = f'measured width {w:.0f} mm, corner lifts ' + ' '.join(f'{1000 * v:.0f}' for k, v in sorted(j.items()) if 'lift_joint' in k) + ' mm'
        tl, tr = s.g('tofl'), s.g('tofr')
        if tl or tr:
            r = [min([q for q in m.ranges if math.isfinite(q) and m.range_min < q < m.range_max] or [float('inf')]) for m in (tl, tr) if m]
            E['tof'] = 'rear sensors: only 2 short-range ToFs, nearest ' + ', '.join('clear' if not math.isfinite(q) else f'{q:.2f} m' for q in r) + '; depth camera looks FORWARD only'
        ws = s.g('ws')
        if ws:
            E['wheels'] = 'wheel states: ' + ' '.join(json.loads(ws.data).get('states') or [])
        return E

    def draw(s):
        c = np.full((H, W, 3), BG, np.uint8); t = lambda x, y, m, col=FG, z=0.55, th=1: cv2.putText(c, m, (x, y), F, z, col, th, cv2.LINE_AA)  # noqa: E731
        ex = s.g('ex') or s.v.get('ex'); E = s.evidence()
        if not ex:
            t(20, 50, f'{KIND.capitalize()}s: waiting for the scenario...', WARN, 0.8, 2); return c
        d = json.loads(ex.data)
        t(20, 42, f'{KIND.capitalize()} {d.get("k", "?")} of {d.get("N", "?")}: {d.get("name", "")}'[:62], HI if KIND == 'shortcoming' else OK, 0.85, 2)
        y = 76
        for line in d.get('what', [])[:3]:
            t(20, y, line[:92], FG, 0.55); y += 26
        t(20, y + 6, ('Watch: ' + d.get('watch', ''))[:90], WARN if KIND == 'shortcoming' else OK, 0.58, 2); y += 40
        t(20, y, 'LIVE EVIDENCE', DIM, 0.45); y += 22
        for k in d.get('focus', []) + [k for k in ('rtf',) if k not in d.get('focus', [])]:
            if k in E:
                for part in (E[k][:100], E[k][100:200]):
                    if part:
                        t(30, y, part, FG if k in d.get('focus', []) else DIM, 0.48); y += 22
        y = max(y + 8, 300); t(20, y, 'ALL ' + KIND.upper() + 'S' + ('  (ticked = shown already)' if KIND == 'shortcoming' else ''), DIM, 0.45); y += 20
        L = d.get('list', [])
        for i, (nm, shown) in enumerate(L):
            xx, yy = 20 + 470 * (i % 2), y + 21 * (i // 2)
            col = HI if i + 1 == d.get('k') else (OK if shown else DIM)
            t(xx, yy, ('[x] ' if shown else '[ ] ') + f'{i + 1}. {nm}'[:46], col, 0.46)
        yy = y + 21 * ((len(L) + 1) // 2) + 4
        if d.get('listed'):
            t(20, yy, ('Not shown live, listed: ' + '; '.join(d['listed']))[:110], DIM, 0.44)
        return c


def main():
    rclpy.init(); n = Win(); cv2.namedWindow(NAME, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL); cv2.resizeWindow(NAME, W, H); tt = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if time.time() - tt > 0.33:
                tt = time.time(); cv2.imshow(NAME, n.draw()); cv2.waitKey(1)
    except KeyboardInterrupt:
        pass


main()
