#!/usr/bin/env python3
"""Laps for the width/height live view: drives the course out and back through masqiller_reconfig's mission_bt, turns the
robot at each end, publishes /demo/status and logs the body shape along the course (logs/reconf_trace.csv).
Position (TF odom -> base_footprint, /odom_gt) comes from the simulator, as in research/reconfig_bt."""
import csv, json, math, os, threading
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
WN, LANE, ENDS, ZONES = {'yosemite_reconf': ('yosemite_core_fast', (35.0, -29.0, math.radians(242.5)), (23.3, 0.0), (
    (2.8, 4.0, 'fallen logs, 620 mm gap'), (8.6, 10.0, 'granite rocks, 90 mm high'), (13.2, 21.2, 'earth bank, tilts 15 deg')))}.get(
    os.environ.get('DEMO_WORLD'), ('reconf_demo', (0.0, 0.0, 0.0), (24.5, 0.0), ((2.5, 3.7, 'narrow passage, 620 mm'), (7.5, 9.0, 'tall rocks, 90 mm'), (12.5, 17.5, 'side slope, 20 deg'),
         (21.0, 22.2, 'narrow passage, 560 mm'))))
LIFTS = [f'{a}_{b}_lift_joint' for a in ('front', 'rear') for b in ('left', 'right')]


class Laps(Node):
    def __init__(s):
        super().__init__('demo_reconf')
        s.lock = threading.Lock(); s.p = None; s.prev = None; s.v = 0.0; s.st = {}; s.js = {}; s.mar = None; s.branch = None
        s.leg = 0; s.phase = 'wait'; s.t_goal = -1e9; s.said = ''; s.t_sent = None
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.ps = s.create_publisher(String, '/demo/status', q); s.pg = s.create_publisher(String, '/bt/goal', 5)
        s.pc = s.create_publisher(Twist, '/cmd_vel', 10); s.po = s.create_publisher(Odometry, '/odom_gt', 10); s.tb = TransformBroadcaster(s)
        s.create_subscription(Twist, '/bt/cmd_vel', s.on_cmd, 10)
        s.create_subscription(String, '/reconfig/status', lambda m: setattr(s, 'st', json.loads(m.data)), 5)
        s.create_subscription(String, '/bt/status', s.on_bt, 10)
        s.create_subscription(Float64, '/stability/margin_deg', lambda m: setattr(s, 'mar', m.data), 10)
        s.create_subscription(JointState, '/joint_states', lambda m: s.js.update(zip(m.name, m.position)), 10)
        s.f = open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'logs/reconf_trace.csv'), 'w', newline='')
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
        if s.phase == 'run':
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

    def say(s, t):
        if t != s.said:
            s.said = t; s.get_logger().info(f'x {s.p[0]:.2f}: {t}'); s.ps.publish(String(data=t))

    def tick(s):
        if s.p is None or not s.st:
            return
        t = s.now(); x, y, z, yaw, roll = s.p; end = ENDS[s.leg % 2]; d = 1 if s.leg % 2 == 0 else -1
        if s.phase == 'wait':                                  # terrain map first, then go
            if 'no_map' not in s.st.get('flags', []):
                s.phase = 'turn'
            return
        if s.phase == 'turn':
            e = (0.0 if d > 0 else math.pi) - yaw; e = math.atan2(math.sin(e), math.cos(e))
            if abs(e) > math.radians(2.0):
                m = Twist(); m.angular.z = math.copysign(min(0.9, max(0.15, 1.5 * abs(e))), e); s.pc.publish(m); s.say('turning round'); return
            s.pc.publish(Twist()); s.phase = 'run'; s.t_goal = -1e9
        if abs(x - end) < 0.35:
            s.leg += 1; s.phase = 'turn'; s.pc.publish(Twist()); return
        if s.branch in ('goal', 'failed', None) and t - s.t_goal > 5.0:     # (re)send; a failed mission gets a fresh start
            s.t_goal = t; n = 8; s.pg.publish(String(data=json.dumps(dict(waypoints=[[end - d * (0.0 + k * 0.5), 0.0] for k in range(int(abs(end - x) / 0.5), -1, -1)]))))
        zone = next((f'{n} {"under the robot" if a - .3 < x < b + .3 else "ahead"}' for a, b, n in (ZONES if d > 0 else ZONES[::-1])
                     if a - .3 < x < b + .3 or 0 < (a - x if d > 0 else x - b) < 2.8), 'clear ground')
        s.say(f'Lap {s.leg // 2 + 1}: {zone}')
        w = 1000 * (0.476 + s.js.get('width_left_joint', 0.0) + s.js.get('width_right_joint', s.js.get('width_left_joint', 0.0)))
        s.w.writerow([round(t, 2), s.leg, round(x, 3), round(y, 3), round(math.degrees(yaw), 1), round(z, 3), round(math.degrees(roll), 1), round(s.v, 3), round(w),
                      round(476 + 2000 * s.st['width'])] + [round(1000 * s.js.get(k, 0)) for k in LIFTS] + [round(1000 * s.st['height']), s.mar and round(s.mar, 1),
                      s.st['speed_limit'], s.branch, '|'.join(s.st['reasons']), '|'.join(s.st['flags'])]); s.f.flush()


rclpy.init(); n = Laps()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
