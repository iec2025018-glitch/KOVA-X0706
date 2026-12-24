#!/usr/bin/env python3
"""Laps for the width/height live view: drives the course out and back through masqiller_reconfig's mission_bt (return
leg in reverse, swerve: no turning; parameter turn_at_ends:=true / env DEMO_TURN=1 turns the robot at each end as before), publishes /demo/status and logs the body shape along the course (logs/reconf_trace.csv).
Position (TF odom -> base_footprint, /odom_gt) comes from the simulator, as in research/reconfig_bt."""
import csv, json, math, os, threading, time
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode, SubscribeOptions
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import TransformBroadcaster
# odom = lane frame: origin and heading of the course in the world
FLAWS = os.environ.get('DEMO_WORLD') == 'flaws' and not os.environ.get('PF_PLAIN')
WN, LANE, ENDS, ZONES = {'flaws': ('flaws_demo', (0.0, 0.0, 0.0), (13.0, 0.0), (
    (1.6, 3.4, 'FLAW: body lifts in the passage (walls read as rough ground), width target jumps (5 cm map)'),
    (4.8, 6.6, 'FLAW: visual-only grass seen as a wall by the depth camera: stops for nothing'),
    (7.8, 12.0, 'FLAW: 5 deg ramp, the 330 rpm motor climbs ~3.2 deg: crawl / stall'))),
    'yosemite_reconf': ('yosemite_core_fast', (35.0, -29.0, math.radians(242.5)), (24.6, 0.0), (
    (2.8, 4.0, 'fallen logs, 620 mm gap'), (8.6, 10.0, 'granite rocks, 90 mm high'), (12.6, 24.1, 'earth bank, tilts 15 deg')))}.get(
    os.environ.get('DEMO_WORLD'), ('reconf_demo', (0.0, 0.0, 0.0), (24.5, 0.0), ((2.5, 3.7, 'narrow passage, 620 mm'), (7.5, 9.0, 'tall rocks, 90 mm'), (12.5, 17.5, 'side slope, 20 deg'),
         (21.0, 22.2, 'narrow passage, 560 mm'))))
SC = [('Reversing blind', ['The depth camera looks forward only. Behind the robot there are just two short-range', 'ToF sensors, and the terrain map has no cells behind it.'],
       'the robot backs into the blue box: nothing in the map behind it', ['tof', 'motor', 'wheels']),
      ('Terrain label wrong off Yosemite', ['The terrain recogniser was trained on Yosemite surfaces only. On this plain grey floor', 'it still picks a Yosemite class (often riverbed/water) and lowers the friction guess.'],
       'the terrain label below vs. the grey floor in the camera', ['label', 'policy']),
      ('Visual odometry fails on plain floor', ['Feature tracking needs texture. A plain floor gives too few points,', 'so camera-based speed has no estimate (the wheels are the only speed source).'],
       'the Feature tracking tile in the vision window: few or no points', ['vo']),
      ('Lifted body + jumpy width in a passage', ['The walls next to the lane count as rough ground, so the body is raised for no reason.', 'The 5 cm terrain map makes the gap estimate (and the width target) jump.'],
       'lift goes up in the passage; target width changes by ~50 mm', ['policy', 'shape']),
      ('Picture-only grass stops the robot', ['The green stalks have no collision (like Yosemite grass tufts), but the depth camera', 'maps them as a wall, so the robot stops / slows for nothing.'],
       'the robot halts in front of grass it could drive through', ['policy', 'motor']),
      ('Motor too weak for a 5 deg ramp', ['The JGB37-520 330 rpm motors climb about 3.2 deg at the measured efficiency.', 'On a 5 deg ramp the robot crawls or stalls at the torque limit.'],
       'commanded vs. actual speed, motor current at the limit', ['motor', 'policy']),
      ('Low simulator speed', ['DART physics at 1 ms plus rendering of the cameras and three windows on a laptop:', 'the simulator runs at about a tenth of real time, so everything looks slow.'],
       'the sim speed number; the true-speed video plays it at real speed', ['rtf'])]
SC_LISTED = ['meadow drag ~9 N > motor thrust ~8.5 N (Yosemite)', 'pose feed lag in big worlds (fixed in the demo)', 'Yosemite bank crawl (see features run)']
FE = [('Narrows for a passage', ['The depth camera sees the gap ahead; the wheels pull in (476 -> 350 mm) before it,', 'while the robot keeps driving.'], 'the wheels move in; width numbers in the vision window', ['shape', 'policy']),
      ('Raises its body over rocks', ['Rocks under the belly: all four lead screws lift the body (up to 80 mm) in time.'], 'the body rises; lift graph in the vision window', ['shape', 'policy']),
      ('Widens and leans on a side slope', ['Spreads the wheels for a wider stance and levels the body with the corner lifts.'], 'width grows, corner lifts differ left/right', ['shape', 'policy']),
      ('Full speed on clear ground', ['Back to home width, body low, up to 0.75 m/s with the real 330 rpm motor model.'], 'speed and motor current', ['motor', 'shape']),
      ('Turns on the spot', ['Swerve modules: the robot turns round in place at each end of the lane.'], 'all four wheels steer', ['motor'])]
# 24 Dec: the robot no longer turns round at the lane ends (a swerve drive reverses); the turn is the comparison option
TURN0 = os.environ.get('DEMO_TURN', '0') == '1'
if not TURN0:
    FE[4] = ('Drives back without turning', ['Swerve modules: the return leg is driven in reverse. The path check looks along the',
             'actual travel direction (the map behind needs the 3D lidar; without it the robot creeps).'], 'heading stays the same', ['motor', 'policy'])
LIFTS = [f'{a}_{b}_lift_joint' for a in ('front', 'rear') for b in ('left', 'right')]


class Laps(Node):
    def __init__(s):
        super().__init__('demo_reconf')
        s.turn = s.declare_parameter('turn_at_ends', TURN0).value          # False: reverse legs (swerve), True: turn round
        s.rev_bt = s.declare_parameter('reverse_via_bt', os.environ.get('DEMO_REVERSE_BT', '1') == '1').value  # flaws reverse
        s.lock = threading.Lock(); s.p = None; s.prev = None; s.v = 0.0; s.st = {}; s.js = {}; s.mar = None; s.branch = None
        s.lab = None
        try:
            from vision_msgs.msg import Classification
            s.create_subscription(Classification, '/perception/terrain_ahead', lambda m: setattr(s, 'lab', max(m.results, key=lambda r: r.score).class_id if m.results else None), 5)
        except ImportError:
            pass
        s.pe = s.create_publisher(String, '/demo/explain', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); s.shown = set(); s.ex = None; s.alt = 0.0
        s.leg = 0; s.phase = 'wait'; s.t_goal = -1e9; s.said = ''; s.t_sent = None; s.t_ex = 0.0
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.ps = s.create_publisher(String, '/demo/status', q); s.pg = s.create_publisher(String, '/bt/goal', 5)
        s.pc = s.create_publisher(Twist, '/cmd_vel', 10); s.po = s.create_publisher(Odometry, '/odom_gt', 10); s.tb = TransformBroadcaster(s)
        s.create_subscription(Twist, '/bt/cmd_vel', s.on_cmd, 10)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'st', json.loads(m.data)), 5)
        s.create_subscription(String, '/bt/status', s.on_bt, 10)
        s.create_subscription(Float64, '/stability/margin_deg', lambda m: setattr(s, 'mar', m.data), 10)
        s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(zip(m.name, m.position)), 10)
        s.f = open(os.environ['PF_TRACE'], 'w', newline='')
        s.w = csv.writer(s.f); s.w.writerow('t leg x y yaw z roll v width_mm target_width_mm h1 h2 h3 h4 target_h margin limit branch reasons flags'.split())
        # dynamic_pose: moving objects only. pose/info lists every object (605 in Yosemite): Python fell behind, the position
        # arrived seconds late and the robot steered on it (12 Dec). Throttled, and stamped with the pose's own sim time.
        o = SubscribeOptions(); o.msgs_per_sec = 40; s.gz = GzNode()
        s.gz.subscribe(Pose_V, f'/world/{WN}/dynamic_pose/info', s.on_pose, o)
        s.create_timer(0.02, s.odom); s.create_timer(0.1, s.tick)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_pose(s, msg):
        for p in msg.pose:
            if p.name == 'masqiller':
                q, a = p.orientation, p.position; h = msg.header.stamp
                with s.lock:
                    X, Y, A = LANE; dx, dy = a.x - X, a.y - Y; yw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) - A
                    s.p = (dx * math.cos(A) + dy * math.sin(A), dy * math.cos(A) - dx * math.sin(A), a.z, math.atan2(math.sin(yw), math.cos(yw)),
                           math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
                    s.tp = (h.sec, h.nsec)
                return

    def on_bt(s, m):
        s.branch = json.loads(m.data).get('branch', s.branch)

    def on_cmd(s, m):
        if s.phase == 'run' or (s.phase == 'reverse' and s.rev_bt):
            s.pc.publish(m)

    def odom(s):
        with s.lock:
            p = s.p; tp = getattr(s, 'tp', None)
        if p is None or tp == s.t_sent:
            return
        s.t_sent = tp; n = Time(seconds=tp[0], nanoseconds=tp[1]); t = n.nanoseconds * 1e-9; x, y, _, yaw, _ = p
        f = TransformStamped(); f.header.stamp = n.to_msg(); f.header.frame_id = 'odom'; f.child_frame_id = 'base_footprint'
        f.transform.translation.x, f.transform.translation.y = x, y
        f.transform.rotation.z, f.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2); s.tb.sendTransform(f)
        o = Odometry(); o.header = f.header; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y; o.pose.pose.orientation = f.transform.rotation
        if s.prev and t - s.prev[0] > 0.04:
            dt = t - s.prev[0]; dx, dy = (x - s.prev[1]) / dt, (y - s.prev[2]) / dt
            s.tw = (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy,
                    math.atan2(math.sin(yaw - s.prev[3]), math.cos(yaw - s.prev[3])) / dt)
            s.v = math.hypot(dx, dy); s.prev = (t, x, y, yaw)
        if not s.prev or t < s.prev[0]:
            s.prev = (t, x, y, yaw); s.tw = (0.0, 0.0, 0.0)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = s.tw
        s.po.publish(o)

    def explain(s, k):
        L, kind = (SC, 'shortcoming') if FLAWS else (FE, 'feature')
        if k is None or k == s.ex and time.time() - s.t_ex < 2:
            return
        s.ex, s.t_ex = k, time.time(); s.shown.add(k); nm, what, watch, focus = L[k - 1]
        s.pe.publish(String(data=json.dumps(dict(kind=kind, k=k, N=len(L), name=nm, what=what, watch=watch, focus=focus,
                                                 list=[[q[0], i + 1 in s.shown] for i, q in enumerate(L)], listed=SC_LISTED if FLAWS else []))))

    def say(s, t):
        if t != s.said:
            s.said = t; s.get_logger().info(f'x {s.p[0]:.2f}: {t}'); s.ps.publish(String(data=t))

    def tick(s):
        if s.p is None or not s.st or getattr(s, 'pf_done', False):
            return
        t = s.now(); x, y, z, yaw, roll = s.p; end = ENDS[s.leg % 2]; d = 1 if s.leg % 2 == 0 else -1
        if s.phase == 'wait':                                  # terrain map first, then go
            s.explain(7 if FLAWS else None)
            if 'no_map' not in s.st.get('flags', []):
                s.phase = 'reverse' if FLAWS else 'turn'; s.t_ph = t
            return
        if s.phase == 'reverse' and s.rev_bt:                 # flaws, 24 Dec: the reverse goes through mission_bt, so the
            if t - s.t_ph < 8.0 and s.branch not in ('path_blocked', 'failed'):   # direction-aware guard can stop it
                if not getattr(s, 'rev_sent', False):
                    s.rev_sent = True; s.pg.publish(String(data=json.dumps(dict(waypoints=[[x - 1.6, y]]))))
                s.explain(1); s.say('reversing through the BT: path check along the travel direction; box 0.5 m behind'); return
            if t - s.t_ph < 11.0:
                if s.branch in ('path_blocked', 'failed') and not getattr(s, 'rev_told', False):
                    s.rev_told = True; s.say(f'stopped before the box ({s.branch})')
                m = Twist(); m.linear.x = 0.3; s.pc.publish(m); return
            s.pc.publish(Twist()); s.phase = 'run'; s.t_goal = -1e9; s.t_prog = (t, x)
        if s.phase == 'reverse':                               # flaws: back into the box behind (no rear depth camera)
            if t - s.t_ph < 4.0:
                m = Twist(); m.linear.x = -0.25; s.pc.publish(m)
                s.explain(1); s.say('FLAW: reversing blind - no rear depth camera, only short ToFs; box 0.5 m behind'); return
            if t - s.t_ph < 7.0:                               # scripted pull-away: the BT's recovery would reverse into the box again
                m = Twist(); m.linear.x = 0.3; s.pc.publish(m); return
            s.pc.publish(Twist()); s.phase = 'run'; s.t_goal = -1e9; s.t_prog = (t, x)
        if FLAWS and s.leg > 0:
            s.pc.publish(Twist()); s.say('Shortcomings run finished'); s.explain(7); return
        if FLAWS and s.phase == 'run':                        # give up on the ramp after 90 sim s without 0.2 m progress
            if x - s.t_prog[1] > 0.2:
                s.t_prog = (t, x)
            elif t - s.t_prog[0] > 90:
                s.leg = 1; return
        if s.phase == 'turn' and not s.turn:                  # swerve: no turn; the next leg is driven in reverse
            s.pc.publish(Twist()); s.phase = 'run'; s.t_goal = -1e9
            if d < 0:
                s.explain(None if FLAWS else 5)
        if s.phase == 'turn':
            e = (0.0 if d > 0 else math.pi) - yaw; e = math.atan2(math.sin(e), math.cos(e))
            if abs(e) > math.radians(2.0):
                m = Twist(); m.angular.z = math.copysign(min(0.9, max(0.15, 1.5 * abs(e))), e); s.pc.publish(m); s.say('turning round'); s.explain(None if FLAWS else 5); return
            s.pc.publish(Twist()); s.phase = 'run'; s.t_goal = -1e9
        if abs(x - end) < 0.35:
            if s.leg + 1 >= int(os.environ.get('PF_LEGS', '1')):     # policyfix harness: stop after PF_LEGS legs
                s.pc.publish(Twist()); s.get_logger().info(f'PF: leg {s.leg} done'); s.pf_done = True
                open(os.environ['PF_TRACE'] + '.done', 'w').write(str(t)); return
            s.leg += 1; s.phase = 'turn'; s.pc.publish(Twist()); return
        if s.branch in ('goal', 'failed', None) and t - s.t_goal > 5.0:     # (re)send; a failed mission gets a fresh start
            s.t_goal = t; n = 8; s.pg.publish(String(data=json.dumps(dict(waypoints=[[end - d * (0.0 + k * 0.5), 0.0] for k in range(int(abs(end - x) / 0.5), -1, -1)]))))
        zone = next((f'{n} {"under the robot" if a - .3 < x < b + .3 else "ahead"}' for a, b, n in (ZONES if d > 0 else ZONES[::-1])
                     if a - .3 < x < b + .3 or 0 < (a - x if d > 0 else x - b) < 2.8), 'clear ground')
        if FLAWS:
            if 'passage' in zone: s.explain(4)
            elif 'grass' in zone: s.explain(5)
            elif 'ramp' in zone: s.explain(6)
            else:
                if time.time() - s.alt > 15: s.alt = time.time(); s.explain(3 if s.ex == 2 else 2)
            lab = f'   [terrain label: {s.lab}]' if s.lab else ''
            s.say((zone if zone.startswith('FLAW') else 'FLAW: plain floor - feature tracking finds nothing to track') .replace(' under the robot', '').replace(' ahead', ' (ahead)') + lab)
        else:
            s.say(f'Lap {s.leg // 2 + 1}: {zone}')
            s.explain(1 if ('logs' in zone or 'passage' in zone) else 2 if 'rock' in zone else 3 if ('bank' in zone or 'slope' in zone) else 4)
        w = 1000 * (0.476 + s.js.get('width_left_joint', 0.0) + s.js.get('width_right_joint', s.js.get('width_left_joint', 0.0)))
        s.w.writerow([round(t, 2), s.leg, round(x, 3), round(y, 3), round(math.degrees(yaw), 1), round(z, 3), round(math.degrees(roll), 1), round(s.v, 3), round(w),
                      round(476 + 2000 * s.st['width'])] + [round(1000 * s.js.get(k, 0)) for k in LIFTS] + [round(1000 * s.st['height']), s.mar and round(s.mar, 1),
                      s.st['speed_limit'], s.branch, '|'.join(s.st['reasons']), '|'.join(s.st['flags'])]); s.f.flush()


rclpy.init(); n = Laps()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
