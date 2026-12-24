#!/usr/bin/env python3
"""Vision + sensor window for the live view (display only: publishes nothing the robot uses).
Top: terrain recognition over the front camera (masqiller_perception), depth camera, feature tracking (this window's
own copy of masqiller_localization VisualOdomCore). Bottom: rear camera, status, per-wheel table, short-range sensors."""
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path.home() / 'ros2_ws/src/masqiller_localization/scripts'))
from visual_odometry import VisualOdomCore, quat_to_R, tf_mat  # noqa: E402

SHAPE = any(k in os.environ.get('DEMO_WORLD', '') for k in ('reconf', 'flaws'))
LEAN = 'reconf' in os.environ.get('DEMO_WORLD', '')            # top view instead of feature tracking (saves CPU)           # width/height view: body-shape drawing instead of the rear camera
WHY = {'gap': 'narrow passage ahead: pull wheels in', 'rough': 'rocks: lift the body', 'side_slope': 'side slope: spread wheels, lean',
       'roll': 'robot tilted: spread wheels', 'step_up': 'step: lift the body', 'step_down': 'step down: lift the body', 'grade': 'slope ahead',
       'margin': 'close to tipping: lower and widen', 'slip': 'wheels slipping: slow down', 'ditch': 'ditch: lift the body'}
W, H, B = 440, 330, 330                      # image tile, bottom strip height
BG, FG, DIM, OKC, WARN, BAD = (34, 30, 28), (235, 235, 235), (150, 150, 150), (110, 210, 120), (60, 190, 250), (80, 80, 240)
F = cv2.FONT_HERSHEY_SIMPLEX
TOF = ['fl_obstacle', 'fr_obstacle', 'bl_obstacle', 'br_obstacle', 'fl_cliff', 'fr_cliff', 'bl_cliff', 'br_cliff']
WH = ['front_left', 'front_right', 'rear_left', 'rear_right']


def rgb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a.copy()


class Panel(Node):
    def __init__(s):
        super().__init__('demo_panel')
        s.img = {}; s.v = {}; s.t = {}; s.core = None; s.K = {}; s.dep = None; s.tvo = -1e9; s.tracks = {}; s.vo = None
        s.hist = []; s.sim0 = s.wall0 = None; s.rtf = None
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        sub = s.create_subscription
        sub(CameraInfo, '/camera/camera_info', lambda m: s.K.__setitem__('c', m), be)
        sub(CameraInfo, '/camera/depth/camera_info', lambda m: s.K.__setitem__('d', m), be)
        sub(Image, '/camera/image_raw', s.on_color, be)
        sub(Image, '/camera/depth/image_raw', s.on_depth, be)
        sub(Image, '/camera_rear/image_raw', lambda m: s.put('rear', m), be)
        sub(Image, '/perception/terrain_class/overlay', lambda m: s.put('terrain', m), be)
        for k, T, t in (('imu', Imu, '/imu/data'), ('ekf', Odometry, '/odometry/filtered'), ('cmd', Twist, '/cmd_vel'),
                        ('js', JointState, '/joint_states'), ('bat', BatteryState, '/battery_state'),
                        ('motor', String, '/motor_model/state'), ('margin', Float64, '/stability/margin_deg'),
                        ('guard', String, '/stability/state'), ('wheels', String, '/terrain/wheel_states'),
                        ('scan', LaserScan, '/scan'), ('rc', String, '/reconfig/status'), ('limit', Float64, '/reconfig/speed_limit')):
            sub(T, t, lambda m, k=k: s.val(k, m), qos_profile_sensor_data)
        if SHAPE:
            sub(Odometry, '/odom_gt', lambda m: s.val('ekf', m), qos_profile_sensor_data)
        for n in TOF:
            sub(LaserScan, '/tof/' + n, lambda m, k=n: s.val(k, m), qos_profile_sensor_data)
        s.pvo = s.create_publisher(String, '/demo/vo', 5)
        sub(String, '/demo/status', lambda m: s.val('tour', m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def val(s, k, m):
        s.v[k] = m; s.t[k] = time.time()

    def put(s, k, m):
        if m.encoding in ('rgb8', 'bgr8'):
            s.img[k] = rgb(m); s.t[k] = time.time()

    def on_depth(s, m):
        if m.encoding == '32FC1':
            s.dep = (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                     np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width])
            s.t['depth'] = time.time()

    def on_color(s, m):
        s.put('cam', m)
        if LEAN or (SHAPE and 'plain floor' not in getattr(s.v.get('tour'), 'data', '')):
            return                                             # feature tracking only where it is the point (VO segment): saves CPU for the simulator
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if t - s.tvo < 0.095 or s.dep is None or abs(s.dep[0] - t) > 0.05 or len(s.K) < 2 or 'cam' not in s.img:
            return
        if s.core is None:
            try:
                tr = s.buf.lookup_transform('base_footprint', m.header.frame_id, rclpy.time.Time()).transform
            except Exception:  # noqa: BLE001
                return
            q, p = tr.rotation, tr.translation
            s.core = VisualOdomCore(np.array(s.K['c'].k).reshape(3, 3), np.array(s.K['d'].k).reshape(3, 3),
                                    tf_mat(quat_to_R((q.x, q.y, q.z, q.w)), [p.x, p.y, p.z]))
        s.tvo = t
        try:
            s.vo = s.core.process(t, cv2.cvtColor(s.img['cam'], cv2.COLOR_BGR2GRAY), s.dep[1])
        except Exception as e:  # noqa: BLE001  display only: a bad frame must not close the window
            s.vo = dict(ok=False, why=type(e).__name__); s.core = None; return
        new = {}
        if s.core.prev is not None:
            k = s.core.stats['keyframes']
            for i, p in zip(s.core.prev['ids'], s.core.prev['pts']):
                new[(k, int(i))] = (s.tracks.get((k, int(i)), []) + [tuple(p)])[-8:]
        s.tracks = new
        v = s.vo or {}
        s.pvo.publish(String(data=json.dumps(dict(ok=bool(v.get('ok')), why=v.get('why'), n=len(new), speed=round(math.hypot(*v['twist'][:2]), 2) if v.get('ok') else None))))

    # ------------------------------------------------------------------ drawing
    def tile(s, img, title, key):
        c = np.full((H, W, 3), 45, np.uint8)
        if img is not None:
            c[:] = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)
        fresh = time.time() - s.t.get(key, 0) < 5.0
        cv2.rectangle(c, (0, 0), (W, 24), BG, -1)
        cv2.putText(c, title + ('' if fresh else '  (no data yet)'), (8, 17), F, 0.47, FG if fresh else WARN, 1, cv2.LINE_AA)
        return c

    def shape(s):
        """body from behind, to scale: measured track width and ride height per side; target as ticks; last 40 s below."""
        c = np.full((B, W, 3), 45, np.uint8); cv2.rectangle(c, (0, 0), (W, 24), BG, -1)
        t = lambda x, y, m, col=FG, z=0.45, th=1: cv2.putText(c, m, (x, y), F, z, col, th, cv2.LINE_AA)  # noqa: E731
        js, rc = s.v.get('js'), s.v.get('rc')
        if js is None or rc is None:
            t(8, 17, 'Body shape  (no data yet)', WARN, 0.47); return c
        t(8, 17, 'Body shape, seen from behind (to scale)', FG, 0.47)
        j = dict(zip(js.name, js.position)); rc = json.loads(rc.data)
        wl = j.get('width_left_joint', 0.0); wr = j.get('width_right_joint', wl)
        L = [1000 * j.get(f'{a}_{b}_lift_joint', 0.0) for a in ('front', 'rear') for b in ('left', 'right')]
        hl, hr = (L[0] + L[2]) / 2000, (L[1] + L[3]) / 2000
        tw, th_ = 476 + 2000 * rc['width'], 1000 * rc['height']; w = 1000 * (0.476 + wl + wr); h = sum(L) / 4
        k, cx, gy = 400, W // 2, 180; X = lambda m: int(cx + k * m)  # noqa: E731
        cv2.line(c, (10, gy), (W - 10, gy), DIM, 1)
        yl, yr = gy - k * (0.066 + hl), gy - k * (0.066 + hr)
        for sg, ww in ((-1, wl), (1, wr)):
            x = sg * (0.238 + ww); y = int(yl if sg < 0 else yr)
            cv2.line(c, (X(sg * 0.12), y - 14), (X(x), y - 14), (190, 170, 120), 5, cv2.LINE_AA)
            cv2.line(c, (X(x), y - 18), (X(x), gy - int(k * 0.04)), (190, 170, 120), 4, cv2.LINE_AA)
            cv2.rectangle(c, (X(x) - 10, gy - int(k * 0.08)), (X(x) + 10, gy), (70, 70, 70), -1)
            cv2.rectangle(c, (X(x) - 10, gy - int(k * 0.08)), (X(x) + 10, gy), FG, 1)
            xt = X(sg * tw / 2000); cv2.line(c, (xt, gy + 2), (xt, gy + 12), WARN, 2)
        cv2.fillPoly(c, [np.array([[X(-.12), int(yl)], [X(.12), int(yr)], [X(.12), int(yr - 34)], [X(-.12), int(yl - 34)]])], (150, 110, 60), cv2.LINE_AA)
        t(10, 46, f'WIDTH  {w:3.0f} mm', OKC if abs(w - tw) < 12 else WARN, 0.6, 2); t(10, 66, f'target {tw:.0f}   (range 236-692)', DIM, 0.4)
        t(245, 46, f'LIFT  {h:2.0f} mm', OKC if abs(h - th_) < 6 or max(L) - min(L) > 6 else WARN, 0.6, 2); t(245, 66, f'base {th_:.0f}   (range 0-80)', DIM, 0.4)
        why = [WHY[q] for q in rc['reasons'] if q in WHY]
        t(10, 202, (' + '.join(why) if why else 'clear ground: normal width, body low, full speed')[:62], OKC if not why else WARN, 0.42)
        t(10, 221, 'corner lifts (mm)  ' + '  '.join(f'{n} {v:.0f}' for n, v in zip(('FL', 'FR', 'RL', 'RR'), L)), FG, 0.42)
        now = js.header.stamp.sec + 1e-9 * js.header.stamp.nanosec
        if not s.hist or now - s.hist[-1][0] > 0.2:
            s.hist.append((now, w, h))
        s.hist = [q for q in s.hist if 0 <= now - q[0] <= 40][-220:]
        a, b, y0, y1 = 70, W - 10, 236, B - 12
        for i, (nm, lo, hi, col) in enumerate((('width', 236, 692, (250, 190, 90)), ('lift', 0, 80, (110, 210, 120)))):
            top = y0 + i * 43; bot = top + 36; cv2.rectangle(c, (a, top), (b, bot), (62, 58, 56), -1); t(10, top + 22, nm, col, 0.42)
            q = [(int(b - (b - a) * (now - r[0]) / 40), int(bot - 2 - (bot - top - 4) * min(1, max(0, (r[1 + i] - lo) / (hi - lo))))) for r in s.hist]
            if len(q) > 1:
                cv2.polylines(c, [np.array(q)], False, col, 2, cv2.LINE_AA)
        return c

    def top(s):
        """seen from above, to scale: chassis, wheels at the measured width and steering angle, width limits dotted."""
        c = np.full((H, W, 3), 45, np.uint8); cv2.rectangle(c, (0, 0), (W, 24), BG, -1); js = s.v.get('js')
        cv2.putText(c, 'Seen from above (to scale, front is up)', (8, 17), F, 0.47, FG, 1, cv2.LINE_AA)
        if js is None:
            return c
        j = dict(zip(js.name, js.position)); wl = j.get('width_left_joint', 0.0); wr = j.get('width_right_joint', wl); k, cx, cy = 480, W // 2, 178
        P = lambda x, y: (int(cx - k * y), int(cy - k * x))  # noqa: E731  body x forward = up, y left
        for lim in (0.118, 0.346):
            for sg in (1, -1):
                for q in range(60, 300, 12):
                    cv2.line(c, (P(0, sg * lim)[0], q), (P(0, sg * lim)[0], q + 4), (95, 90, 86), 1)
        for nm, sx, sg, ww in (('front_left', 1, 1, wl), ('front_right', 1, -1, wr), ('rear_left', -1, 1, wl), ('rear_right', -1, -1, wr)):
            y = sg * (0.238 + ww); x = sx * 0.1403; a = next((v for q, v in j.items() if nm in q and 'steer' in q), 0.0)
            cv2.line(c, P(x, sg * 0.12), P(x, y), (190, 170, 120), 6, cv2.LINE_AA)
            b = cv2.boxPoints((P(x, y), (14, 40), -math.degrees(a))).astype(int); cv2.fillPoly(c, [b], (70, 70, 70)); cv2.polylines(c, [b], True, FG, 1, cv2.LINE_AA)
        cv2.rectangle(c, P(0.2, 0.12), P(-0.2, -0.12), (150, 110, 60), -1); w = 0.476 + wl + wr
        a, b = P(-0.25, 0.238 + wl), P(-0.25, -0.238 - wr); cv2.arrowedLine(c, (cx, a[1]), a, OKC, 2, cv2.LINE_AA, 0, 0.08); cv2.arrowedLine(c, (cx, a[1]), b, OKC, 2, cv2.LINE_AA, 0, 0.08)
        cv2.putText(c, f'{1000 * w:.0f} mm wide', (cx - 55, a[1] + 22), F, 0.55, OKC, 2, cv2.LINE_AA)
        return c

    def features(s):
        im = s.img.get('cam')
        if im is None:
            return None
        im = im.copy(); k = 1 / (s.core.P['scale'] if s.core else 0.5)
        for tr in s.tracks.values():
            p = (np.array(tr) * k).astype(int)
            cv2.polylines(im, [p.reshape(-1, 1, 2)], False, (60, 220, 250), 1, cv2.LINE_AA)
            cv2.circle(im, tuple(int(v) for v in p[-1]), 3, (110, 230, 110), -1)
        return im

    def draw(s):
        dep = None
        if s.dep is not None:
            d = s.dep[1]; g = np.isfinite(d) & (d > 0.1)
            dep = cv2.applyColorMap((255 - np.clip(np.where(g, d, 0) / 6.0, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            dep[~g] = 0
        n = len(s.tracks); sp = ''
        if s.vo is not None:
            sp = f', {math.hypot(*s.vo["twist"][:2]):.2f} m/s' if s.vo.get('ok') else f', no estimate ({s.vo.get("why")})'
        terr = s.img.get('terrain')
        top = np.hstack([s.tile(terr if terr is not None else s.img.get('cam'), 'Front camera' if LEAN else 'Front camera + terrain recognition', 'cam' if LEAN else 'terrain'),
                         s.tile(dep, 'Depth camera (red near, blue 6 m)', 'depth'),
                         s.top() if LEAN else s.tile(s.features(), f'Feature tracking: {n} points{sp}', 'cam')])
        bot = np.full((B, W * 3, 3), BG, np.uint8)
        bot[:, :W] = s.shape() if SHAPE else cv2.resize(s.tile(s.img.get('rear'), 'Rear camera', 'rear'), (W, B))

        def tx(x, y, t, c=FG, z=0.45):
            cv2.putText(bot, t, (x, y), F, z, c, 1, cv2.LINE_AA)
        x, y = W + 14, 20
        g = lambda k: s.v.get(k) if time.time() - s.t.get(k, 0) < 5.0 or k == 'tour' else None  # noqa: E731
        tx(x, y, 'STATUS', DIM); m = g('tour')
        tx(x, y + 22, (m.data if m else 'starting')[:62], OKC if m else WARN, 0.43)
        L = []
        i, e, c, b = g('imu'), g('ekf'), g('cmd'), g('bat')
        if i:
            q = i.orientation
            r = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
            p = math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
            L.append(('IMU', f'roll {r:+5.1f}  pitch {p:+5.1f} deg   turn {math.degrees(i.angular_velocity.z):+5.1f} deg/s', FG))
        else:
            L.append(('IMU', 'no data', WARN))
        L.append(('Commanded', f'fwd {c.linear.x:+.2f}  side {c.linear.y:+.2f} m/s   turn {math.degrees(c.angular.z):+5.1f} deg/s' if c else 'idle', FG))
        L.append(('Measured', f'fwd {e.twist.twist.linear.x:+.2f}  side {e.twist.twist.linear.y:+.2f} m/s' if e else 'no data', FG if e else WARN))
        L.append(('Position', f'x {e.pose.pose.position.x:+.2f}  y {e.pose.pose.position.y:+.2f} m (odometry)' if e else 'no data', FG if e else WARN))
        a = g('scan')
        if SHAPE:
            lm = g('limit'); L.append(('Speed limit', f'{lm.data:.2f} m/s (set by the terrain ahead)' if lm else 'no data', FG))
        elif a:
            r = np.array(a.ranges); r = r[np.isfinite(r) & (r > a.range_min)]
            L.append(('Lidar', f'{len(r)} returns, nearest {r.min():.2f} m' if len(r) else 'no returns', FG))
        else:
            L.append(('Lidar', 'no data', WARN))
        L.append(('Battery', f'{b.voltage:.2f} V   {-b.current:.2f} A   {100*b.percentage:.1f} %' if b else 'no data', FG if b else WARN))
        mg, gs = g('margin'), g('guard')
        L.append(('Tip margin', f'{mg.data:.1f} deg   guard: {gs.data if gs else "?"}' if mg else 'no data',
                  (OKC if gs and gs.data == 'ok' else BAD) if mg else WARN))
        now = s.get_clock().now().nanoseconds * 1e-9
        if s.sim0 is None or time.time() - s.wall0 > 5:
            if s.sim0 is not None:
                s.rtf = (now - s.sim0) / (time.time() - s.wall0)
            s.sim0, s.wall0 = now, time.time()
        L.append(('Sim speed', f'{s.rtf:.2f} x real time' if s.rtf is not None else '...', FG))
        for j, (k, t, col) in enumerate(L):
            tx(x, y + 52 + 30 * j, k, DIM); tx(x + 95, y + 52 + 30 * j, t, col, 0.43)
        x = 2 * W + 14; tx(x, 20, 'WHEELS', DIM)
        for j, t in enumerate(('speed', 'steer', 'current', 'temp', 'state')):
            tx(x + 62 + 72 * j, 20, t, DIM, 0.4)
        js, mo = g('js'), g('motor'); mo = json.loads(mo.data) if mo else None
        try:
            ws = json.loads(g('wheels').data)
        except Exception:  # noqa: BLE001
            ws = {}
        ws = {w['name']: w for w in ws.get('wheels', [])}
        for j, k in enumerate(WH):
            yy = 46 + 25 * j; tx(x, yy, ''.join(p[0] for p in k.split('_')).upper())
            if js:
                idx = {nm: q for q, nm in enumerate(js.name)}
                wi = next((q for nm, q in idx.items() if k in nm and 'wheel' in nm), None)
                si = next((q for nm, q in idx.items() if k in nm and 'steer' in nm), None)
                if wi is not None and len(js.velocity) > wi:
                    tx(x + 62, yy, f'{js.velocity[wi] * 0.04:+.2f} m/s', z=0.4)
                if si is not None:
                    tx(x + 134, yy, f'{math.degrees(js.position[si]):+4.0f} deg', z=0.4)
            if mo:
                tx(x + 206, yy, f'{mo["i_motor"][j]:+.2f} A', z=0.4)
                T = mo['temp_c'][j]; tx(x + 278, yy, f'{T:.0f} C', BAD if T > 110 else WARN if T > 80 else FG, 0.4)
            st = ws[k].get('state', '-') if k in ws else '-'
            tx(x + 350, yy, str(st)[:8], {'OK': OKC, '-': DIM}.get(str(st), WARN), 0.4)
        tx(x, 166, 'SHORT-RANGE SENSORS (m)', DIM)
        for j, k in enumerate(TOF):
            m = g(k); r = None
            if m:
                a = [q for q in m.ranges if math.isfinite(q) and m.range_min < q < m.range_max]; r = min(a) if a else None
            xx, yy = x + 205 * (j // 4), 190 + 34 * (j % 4)
            nm = {'f': 'front', 'b': 'back'}[k[0]] + {'l': ' L', 'r': ' R'}[k[1]] + (' ahead' if 'obst' in k else ' down')
            tx(xx, yy, nm, z=0.4)
            f = 0 if r is None else min(r / 2.0, 1.0)
            cv2.rectangle(bot, (xx, yy + 6), (xx + 130, yy + 14), (70, 66, 62), -1)
            cv2.rectangle(bot, (xx, yy + 6), (xx + int(130 * f), yy + 14), BAD if r and r < 0.15 and 'obst' in k else (200, 170, 90), -1)
            tx(xx + 138, yy + 14, f'{r:.2f}' if r else ('clear' if m else '-'), FG if m else DIM, 0.4)
        m = s.v.get('tour')
        if m and m.data.startswith('FLAW'):                    # caption band over the camera tiles
            cv2.rectangle(top, (0, H - 34), (W * 3, H), (0, 0, 0), -1)
            cv2.putText(top, m.data[:120], (10, H - 11), F, 0.55, (60, 220, 255), 1, cv2.LINE_AA)
        return np.vstack([top, bot])


def main():
    rclpy.init(); n = Panel(); cv2.setNumThreads(1); name = 'Masqiller: vision and sensors'
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL); cv2.resizeWindow(name, W * 3, H + B)
    t = tsave = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.02)
            if time.time() - t > (0.33 if SHAPE else 0.2):        # 3 Hz redraw in the width/height demos
                t = time.time(); im = n.draw(); cv2.imshow(name, im); cv2.waitKey(1)
                if t - tsave > 10:
                    tsave = t; cv2.imwrite(str(Path(__file__).parent / 'logs/panel_latest.png'), im)
    except KeyboardInterrupt:
        pass


main()
