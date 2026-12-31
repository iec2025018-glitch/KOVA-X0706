#!/usr/bin/env python3
"""Nav2 goals with SLAM (no pre-built map). Run inside planning/harness.sh. Env: GOALS 'x,y[,drop];...' (world; 'drop' =
drop a box on the planned path after 2 m), RECONF=1 (also run the resize policy), ARENA=1 (clearance to arena boxes)."""
import json, math, os, subprocess, sys, threading, time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'planning')); sys.path.insert(0, HERE)
from common import start, stop, gt, yaw_of, wrap
from gen_arena import BOXES

def clearance(px, py, yaw, hy):
    """min distance footprint rectangle <-> any arena box (0 = overlap), sampling the rectangle outline."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for k in range(13):
        a = -1 + k / 6
        pts += [(0.24 * a, hy), (0.24 * a, -hy), (0.24, hy * a), (-0.24, hy * a)]
    best = 9.0
    for lx, ly in pts:
        wx, wy = px + c * lx - s * ly, py + s * lx + c * ly
        for n, (x, y, sx, sy) in BOXES.items():
            d = math.hypot(max(abs(wx - x) - sx / 2, 0), max(abs(wy - y) - sy / 2, 0))
            if d < best: best, who = d, n
    return best

class T(Node):
    def __init__(s):
        super().__init__('arena_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = s.plan = None; s.width = 0.0; s.rec = 0
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.create_subscription(Path, '/plan', lambda m: setattr(s, 'plan', m), 5)
        s.create_subscription(JointState, '/joint_states', s.js, 20)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')
        s.status = None
        s.create_subscription(String, '/narrow_gap/status', lambda m: setattr(s, 'status', m.data), 5)
        s.gpub = s.create_publisher(PoseStamped, '/narrow_gap/goal', 5)
        if os.environ.get('FAR') == '1':
            s.create_subscription(String, '/far_goal/status', lambda m: setattr(s, 'status', m.data), 5)
            s.gpub = s.create_publisher(PoseStamped, '/far_goal/goal', 5)
    def js(s, m):
        if 'width_left_joint' in m.name: s.width = m.position[m.name.index('width_left_joint')]
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def spin(s, sec):
        t0, w0 = s.now(), time.time()
        while s.now() - t0 < sec and time.time() - w0 < 60 + 20 * sec: rclpy.spin_once(s, timeout_sec=0.05)

def P(o):
    p = o.pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)

def main():
    rclpy.init(); n = T()
    procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'loc'),
             start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true'] + (['narrow_gap:=true'] if os.environ.get('NARROW') == '1' else []) + (['far_goals:=true'] if os.environ.get('FAR') == '1' else []), 'nav')]
    try:
        w0 = time.time()
        while not (n.odom and n.ac.server_is_ready()) and time.time() - w0 < 400: rclpy.spin_once(n, timeout_sec=0.05)
        if not (n.odom and n.ac.server_is_ready()):
            print('NAV2_NOT_UP', flush=True); return
        if os.environ.get('RECONF') == '1':
            procs.append(start(['ros2', 'launch', 'masqiller_reconfig', 'reconfig.launch.py', 'mode:=anticipatory'], 'reconf'))
        n.spin(8.0)
        g0, o0 = gt(), P(n.odom)
        cur = [g0]
        def poll():
            while True:
                try: cur[0] = gt()
                except Exception: time.sleep(1.0)
        threading.Thread(target=poll, daemon=True).start()
        dyaw = wrap(o0[2] - g0['yaw']); c, s = math.cos(dyaw), math.sin(dyaw)
        print('START ' + json.dumps(dict(gt=[g0['x'], g0['y'], g0['yaw']], odom=o0, width=n.width)), flush=True)
        def world():          # robot pose in world (gz model pose, polled in a thread)
            g = cur[0]; return g['x'], g['y'], g['yaw']
        tmo = float(os.environ.get('GOAL_TIMEOUT', 150))
        for spec in os.environ['GOALS'].split(';'):
            f = spec.split(','); wx, wy = float(f[0]), float(f[1]); drop = f[2:] == ['drop']
            if f[2:] == ['narrow']:       # test only: force the narrowest width before this goal
                pw = n.create_publisher(Float64, '/track_width_offset', 10)
                for _ in range(24): pw.publish(Float64(data=-0.12)); n.spin(0.5)
                print('NARROWED ' + json.dumps(dict(width=round(n.width, 3))), flush=True)
            sx, sy, _ = world()
            g = NavigateToPose.Goal(); g.pose = PoseStamped(); g.pose.header.frame_id = 'map'
            dx, dy = wx - g0['x'], wy - g0['y']
            g.pose.pose.position.x, g.pose.pose.position.y = o0[0] + c * dx - s * dy, o0[1] + s * dx + c * dy
            # face the direction of travel
            h = math.atan2(wy - sy, wx - sx) + dyaw
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            def fb(m): n.rec = m.feedback.number_of_recoveries
            n.rec = 0; n.plan = None
            if '1' in (os.environ.get('NARROW'), os.environ.get('FAR')):
                n.status = None; t0, w0 = n.now(), time.time(); mc = 9.0; wmin = n.width; trail = []; path = 0.0; last = (sx, sy); tc = 0
                for _ in range(100):
                    if n.gpub.get_subscription_count(): break
                    n.spin(0.2)
                n.gpub.publish(g.pose)
                while n.status is None and n.now() - t0 < tmo and time.time() - w0 < tmo * 8:
                    rclpy.spin_once(n, timeout_sec=0.05)
                    if n.now() - tc < 0.2: continue
                    tc = n.now(); x, y, yaw = world()
                    path += math.hypot(x - last[0], y - last[1]); last = (x, y); trail.append((round(x, 2), round(y, 2)))
                    mc = min(mc, clearance(x, y, yaw, 0.36 + n.width)); wmin = min(wmin, n.width)
                    pole = os.environ.get('POLE')     # 'trigger_x,pole_x,height': thin pole appears dead ahead
                    if pole and 'pole' not in BOXES:
                        tx, px, ph = map(float, pole.split(','))
                        if x > tx:
                            BOXES['pole'] = (px, y, 0.03, 0.03)
                            sdf = ("<sdf version='1.9'><model name='pole'><static>true</static><link name='l'><collision name='c'><geometry><cylinder><radius>0.015</radius>"
                                   f"<length>{ph}</length></cylinder></geometry></collision><visual name='v'><geometry><cylinder><radius>0.015</radius><length>{ph}</length></cylinder></geometry></visual></link></model></sdf>")
                            r = subprocess.run(['gz', 'service', '-s', f"/world/{os.environ['WORLD']}/create", '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '15000', '--req',
                                                f'sdf: "{sdf}" pose: {{position: {{x: {px} y: {y:.3f} z: {ph / 2}}}}}'], capture_output=True, text=True)
                            print('POLE ' + json.dumps(dict(at=[px, round(y, 3)], robot_x=round(x, 2), ok='true' in r.stdout)), flush=True)
                x, y, yaw = world()
                print('GOAL ' + json.dumps(dict(goal=[wx, wy], node=json.loads(n.status) if n.status else 'TIMEOUT', sim_s=round(n.now() - t0, 1),
                      end=[round(x, 2), round(y, 2)], end_err=round(math.hypot(x - wx, y - wy), 2), path_m=round(path, 1),
                      min_clear_m=round(mc, 3), width_offset_min=round(wmin, 3))), flush=True)
                print('TRAIL ' + json.dumps(trail[::10]), flush=True); n.spin(3.0); continue
            fut = n.ac.send_goal_async(g, feedback_callback=fb); rclpy.spin_until_future_complete(n, fut, timeout_sec=60)
            hnd = fut.result()
            if not (hnd and hnd.accepted): print('GOAL ' + json.dumps(dict(goal=[wx, wy], status='rejected')), flush=True); continue
            res = hnd.get_result_async()
            t0, w0 = n.now(), time.time(); path = 0.0; last = (sx, sy); mc = 9.0; wmin = wmax = n.width; dropped = None; tc = 0
            trail = []
            while not res.done() and n.now() - t0 < tmo and time.time() - w0 < tmo * 8:
                rclpy.spin_once(n, timeout_sec=0.05)
                if n.now() - tc < 0.2: continue
                tc = n.now(); x, y, yaw = world()
                path += math.hypot(x - last[0], y - last[1]); last = (x, y)
                trail.append((round(x, 2), round(y, 2)))
                if os.environ.get('ARENA') == '1': mc = min(mc, clearance(x, y, yaw, 0.36 + n.width))
                wmin, wmax = min(wmin, n.width), max(wmax, n.width)
                if drop and dropped is None and path > 1.5 and n.plan and len(n.plan.poses) > 40:
                    q = n.plan.poses[35].pose.position          # ~1.75 m ahead on the current plan (map frame)
                    mx, my = q.x - o0[0], q.y - o0[1]
                    bx, by = g0['x'] + c * mx + s * my, g0['y'] - s * mx + c * my
                    BOXES['dropped'] = (bx, by, 0.5, 0.5)
                    sdf = ("<sdf version='1.9'><model name='dropped'><static>true</static><link name='l'><collision name='c'><geometry><box><size>0.5 0.5 0.6</size></box></geometry></collision>"
                           "<visual name='v'><geometry><box><size>0.5 0.5 0.6</size></box></geometry></visual></link></model></sdf>")
                    r = subprocess.run(['gz', 'service', '-s', f"/world/{os.environ['WORLD']}/create", '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '15000', '--req',
                                        f'sdf: "{sdf}" pose: {{position: {{x: {bx:.2f} y: {by:.2f} z: 0.3}}}}'], capture_output=True, text=True)
                    dropped = dict(at=[round(bx, 2), round(by, 2)], ok='true' in r.stdout)
            if res.done(): status = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(res.result().status, res.result().status); err = res.result().result.error_code
            else:
                status, err = 'TIMEOUT', None; cf = hnd.cancel_goal_async(); rclpy.spin_until_future_complete(n, cf, timeout_sec=30)
            x, y, yaw = world()
            rec = dict(goal=[wx, wy], status=status, error=err, sim_s=round(n.now() - t0, 1), end=[round(x, 2), round(y, 2)], end_err=round(math.hypot(x - wx, y - wy), 2),
                       path_m=round(path, 1), straight_m=round(math.hypot(wx - sx, wy - sy), 1), recoveries=n.rec,
                       min_clear_m=round(mc, 3) if os.environ.get('ARENA') == '1' else None, width_offset=[round(wmin, 3), round(wmax, 3)])
            if dropped: rec['dropped'] = dropped
            print('GOAL ' + json.dumps(rec), flush=True)
            print('TRAIL ' + json.dumps(trail[::10]), flush=True)
            n.spin(3.0)
    finally:
        for p in reversed(procs): stop(p)
        rclpy.shutdown()
main()
