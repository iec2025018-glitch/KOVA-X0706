#!/usr/bin/env python3
"""Goal tour for the live view. Sends the goals of DEMO_WORLD (maze | yosemite) to Nav2 one by one; publishes /demo/status (text) and /demo/goals
(markers). A goal pose set by hand in RViz (/goal_pose) ends the tour so the user has control."""
import math
import os
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# world: (spawn x, y, yaw), goals in world coordinates; the map frame starts at the spawn pose
ROUTES = {'maze': ((-2.0, 0.0, 1.5708), [(-2.5, 4.5), (-7.5, 7.5), (-8.5, 2.0), (-9.5, -2.5), (-8.5, -8.5), (-1.0, -8.0),
                                         (8.0, -2.0), (9.0, 3.5), (7.0, 8.0), (2.0, 0.5)]),
          'yosemite': ((36.2, -29.8, -2.013), [(34.4, -33.6), (31.8, -37.2), (29.0, -40.7), (26.5, -44.4), (24.5, -48.5),
                                               (21.7, -51.7), (18.9, -55.1)])}
(X0, Y0, A0), WORLD = ROUTES[os.environ.get('DEMO_WORLD', 'maze')]
C0, S0 = math.cos(A0), math.sin(A0)
GOALS = [(C0 * (x - X0) + S0 * (y - Y0), -S0 * (x - X0) + C0 * (y - Y0)) for x, y in WORLD]
TIMEOUT, NEAR, NEAR_S = 180.0, 0.20, 10.0   # sim s; within NEAR m for NEAR_S s counts as reached in position


class Tour(Node):
    def __init__(s):
        super().__init__('demo_tour')
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.ps = s.create_publisher(String, '/demo/status', q); s.pm = s.create_publisher(MarkerArray, '/demo/goals', q)
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        s.manual = False; s.create_subscription(PoseStamped, '/goal_pose', s.on_manual, 1)
        s.res = [None] * len(GOALS)

    def on_manual(s, _m):
        s.manual = True

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def say(s, t):
        s.get_logger().info(t); s.ps.publish(String(data=t))

    def markers(s, cur):
        a = MarkerArray()
        for i, (x, y) in enumerate(GOALS):
            for k in (0, 1):
                m = Marker(); m.header.frame_id = 'map'; m.ns = ('goal', 'number')[k]; m.id = i
                m.type = (Marker.CYLINDER, Marker.TEXT_VIEW_FACING)[k]
                m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, (0.02, 0.45)[k]
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = 0.4; m.scale.z = (0.04, 0.4)[k]
                c = (1.0, 0.8, 0.1) if i == cur else {True: (0.2, 0.85, 0.3), False: (0.9, 0.25, 0.2), None: (0.6, 0.6, 0.65)}[s.res[i]]
                m.color.r, m.color.g, m.color.b = (1.0, 1.0, 1.0) if k else c; m.color.a = 0.9
                m.text = str(i + 1); a.markers.append(m)
        s.pm.publish(a)

    def dist(s, x, y):
        try:
            t = s.buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
            return math.hypot(t.x - x, t.y - y)
        except Exception:  # noqa: BLE001
            return float('inf')

    def spin_until(s, f):
        while rclpy.ok() and not f.done():
            rclpy.spin_once(s, timeout_sec=0.1)
        return f.result()

    def run(s):
        s.say('Waiting for Nav2 to start'); s.markers(None)
        while rclpy.ok() and not (s.ac.server_is_ready() and s.dist(0, 0) < 5.0):
            rclpy.spin_once(s, timeout_sec=0.2)
        t0 = s.now()
        while rclpy.ok() and s.now() - t0 < 5.0:
            rclpy.spin_once(s, timeout_sec=0.1)
        for i, (x, y) in enumerate(GOALS):
            if s.manual:
                break
            for attempt in range(20):                     # Nav2 rejects goals until its lifecycle is active
                g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
                g.pose.header.stamp = s.get_clock().now().to_msg()
                g.pose.pose.position.x, g.pose.pose.position.y, g.pose.pose.orientation.w = x, y, 1.0
                h = s.spin_until(s.ac.send_goal_async(g))
                if h.accepted:
                    break
                t1 = s.now()
                while rclpy.ok() and s.now() - t1 < 2.0:
                    rclpy.spin_once(s, timeout_sec=0.1)
            if not h.accepted:
                s.res[i] = False; s.say(f'Goal {i+1}: rejected by Nav2'); continue
            s.markers(i); s.say(f'Driving to goal {i+1} of {len(GOALS)}')
            rf = h.get_result_async(); t0 = s.now(); near = None; why = ''
            while rclpy.ok() and not rf.done() and not s.manual:
                rclpy.spin_once(s, timeout_sec=0.1)
                near = (near or s.now()) if s.dist(x, y) < NEAR else None
                if near and s.now() - near > NEAR_S:
                    why = 'near'; break
                if s.now() - t0 > TIMEOUT:
                    why = 'timeout'; break
            if s.manual:
                break
            if why:
                s.spin_until(h.cancel_goal_async()); s.spin_until(rf)
                s.res[i] = why == 'near'
                s.say(f'Goal {i+1}: ' + ('reached position, not final heading' if why == 'near' else 'gave up (time limit)'))
            else:
                s.res[i] = rf.result().status == GoalStatus.STATUS_SUCCEEDED
                s.say(f'Goal {i+1}: ' + ('reached' if s.res[i] else f'failed (Nav2 error {rf.result().result.error_code})'))
            s.markers(None)
        s.say('Manual goal set in RViz: tour ended' if s.manual else
              f'Tour done: {sum(r is True for r in s.res)} of {len(GOALS)} goals reached. Click "2D Goal Pose" in RViz to drive')
        s.markers(None)
        rclpy.spin(s)


rclpy.init()
try:
    Tour().run()
except KeyboardInterrupt:
    pass
