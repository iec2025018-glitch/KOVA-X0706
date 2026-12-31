#!/usr/bin/env python3
"""Opt-in: get through openings that only the NARROWED rover fits (nav.launch.py narrow_gap:=true / MASQ_NARROW_GAP).

Send goals to /narrow_gap/goal (PoseStamped, map); result on /narrow_gap/status (JSON). Why a separate node: the Nav2
planner's clearance radius is the robot's half LENGTH (0.26 m padded) at every width, and it never changes the width.

Flow: plain Nav2 while a full-width route exists on the global costmap. Otherwise, if a route exists for the narrow
rover: Nav2 to a pose in front of the opening -> narrow -> wait until the MEASURED width (/chassis/width_measured,
needs chassis_feedback) is narrow -> measure the opening with the LiDAR -> drive straight through (odom frame) ->
restore width -> Nav2 on. Anything not confirmed = stop and refuse.
"""
import heapq
import json
import math
import os

import cv2
import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Float64, String

TRACK_NARROW_MAX = 0.241   # m measured wheel track that counts as narrowed (min 0.236)
OVERALL_NARROW = 0.48      # m overall width when narrowed
SIDE_MARGIN = 0.04         # m needed on each side (LiDAR-measured opening)
R_HOME = 0.37              # m clearance radius: full width fits
R_ROUTE = 0.18             # m clearance radius on the costmap to call something a candidate opening
APPROACH = 0.75            # m entry / exit distance from the middle of the opening


def clearance_grid(cm):
    md = cm.metadata
    a = np.array(cm.data, dtype=np.uint8).reshape(md.size_y, md.size_x)
    free = (a != 254).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * md.resolution, md


def route(dist, md, start, goal, radius):
    """Dijkstra over cells with clearance >= radius (>= R_ROUTE within 0.5 m of the ends). -> [(x, y)] or None."""
    res, ox, oy = md.resolution, md.origin.position.x, md.origin.position.y
    h, w = dist.shape
    cell = lambda p: (int((p[1] - oy) / res), int((p[0] - ox) / res))
    s, g = cell(start), cell(goal)
    if not all(0 <= c[0] < h and 0 <= c[1] < w for c in (s, g)):
        return None
    ok = dist >= radius
    yy, xx = np.mgrid[0:h, 0:w]
    for c in (s, g):
        ok |= ((yy - c[0]) ** 2 + (xx - c[1]) ** 2 <= (0.5 / res) ** 2) & (dist >= min(radius, R_ROUTE))
    ok[s] = True
    hyp = lambda c: max(abs(c[0] - g[0]), abs(c[1] - g[1])) + 0.414 * min(abs(c[0] - g[0]), abs(c[1] - g[1]))
    best, prev, q = {s: 0.0}, {}, [(hyp(s), 0.0, s)]
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while q:
        _f, d, c = heapq.heappop(q)
        if c == g:
            out = [c]
            while c in prev:
                c = prev[c]
                out.append(c)
            return [(ox + (j + 0.5) * res, oy + (i + 0.5) * res) for i, j in reversed(out)]
        if d > best[c]:
            continue
        for di, dj, step in moves:
            n = (c[0] + di, c[1] + dj)
            if 0 <= n[0] < h and 0 <= n[1] < w and ok[n]:
                nd = d + step * (1.0 if dist[n] >= R_HOME + 0.03 else 4.0)
                if nd < best.get(n, 1e18):
                    best[n], prev[n] = nd, c
                    heapq.heappush(q, (nd + hyp(n), nd, n))
    return None


def sane(path, start, goal):
    """False for a missing route or a far detour (through unexplored space): do not chase openings out there."""
    if path is None:
        return False
    return sum(math.dist(a, b) for a, b in zip(path, path[1:])) <= 2.0 * math.dist(start, goal) + 6.0


def find_opening(dist, md, path):
    """first opening (lethal on both sides) on the path too tight for full width -> (cx, cy, heading) or None."""
    res, ox, oy = md.resolution, md.origin.position.x, md.origin.position.y
    at = lambda x, y: dist[int((y - oy) / res), int((x - ox) / res)] \
        if 0 <= int((y - oy) / res) < dist.shape[0] and 0 <= int((x - ox) / res) < dist.shape[1] else 0.0
    tight = [i for i, p in enumerate(path) if at(*p) < R_HOME and math.dist(p, path[0]) > 0.3]
    if not tight:
        return None
    runs = [[tight[0]]]
    for i in tight[1:]:
        if i - runs[-1][-1] > 3:
            runs.append([])
        runs[-1].append(i)
    for run in runs:
        op = opening_at(at, res, path, run)
        if op is not None:
            return op
    return None


def opening_at(at, res, path, run):
    low = min(at(*path[i]) for i in run)
    mids = [i for i in run if at(*path[i]) <= low + res]
    i = mids[len(mids) // 2]
    c = path[i]
    a, b = path[max(0, i - 12)], path[min(len(path) - 1, i + 12)]
    travel = math.atan2(b[1] - a[1], b[0] - a[0])
    best = None
    for dth in np.radians(np.arange(-48, 49, 3)):
        th = travel + dth
        for off in np.arange(-0.14, 0.141, 0.02):
            px, py = c[0] - off * math.sin(th), c[1] + off * math.cos(th)
            score = min(at(px + u * math.cos(th), py + u * math.sin(th)) for u in np.arange(-0.45, 0.451, 0.05))
            key = (round(float(score), 3), -abs(dth), -abs(off))
            if best is None or key > best[0]:
                best = (key, px, py, th)
    px, py, th = best[1], best[2], best[3]
    for side in (1, -1):    # a wall corner that the path only grazes is not an opening
        if not any(at(px - side * v * math.sin(th) + u * math.cos(th), py + side * v * math.cos(th) + u * math.sin(th)) == 0.0
                   for v in np.arange(0.05, 0.56, 0.04) for u in (-0.1, -0.05, 0.0, 0.05, 0.1)):
            return None
    return px, py, math.atan2(math.sin(th), math.cos(th))


class NarrowGap(Node):
    def __init__(self):
        super().__init__('narrow_gap')
        self.cm = self.scan = self.goal = None
        self.width, self.width_t = None, -1e9
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda m: setattr(self, 'cm', m), latched)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Float64, '/chassis/width_measured', self.on_width, 10)
        self.create_subscription(PoseStamped, '/narrow_gap/goal', lambda m: setattr(self, 'goal', m), 5)
        # opt-in (change 55): the L2 cannot see things lower than ~0.5 m right ahead (camera below it); check depth too
        self.use_depth = (os.environ.get('MASQ_GAP_DEPTH') or 'false') == 'true'
        self.depth = self.cam = None
        if self.use_depth:
            self.create_subscription(Image, '/camera/depth/image_raw', lambda m: setattr(self, 'depth', m),
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: setattr(self, 'cam', m),
                                     qos_profile_sensor_data)
        self.pub_status = self.create_publisher(String, '/narrow_gap/status', latched)
        self.pub_w = self.create_publisher(Float64, '/track_width_offset', 10)
        self.pub_reconf = self.create_publisher(String, '/reconfig/command', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ac = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)

    def on_width(self, m):
        self.width, self.width_t = m.data, self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin(self, sec):
        t0 = self.now()
        while rclpy.ok() and self.now() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.02)

    def pose(self, frame, child='base_footprint'):
        try:
            t = self.tf.lookup_transform(frame, child, Time()).transform
        except tf2_ros.TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def stop_robot(self):
        for _ in range(3):
            self.pub_cmd.publish(Twist())
            self.spin(0.1)

    def set_width(self, offset):
        """offset None = hand the width back to the resize policy (home width if it is not running)."""
        cmd = {'mode': 'auto'} if offset is None else {'mode': 'set', 'width': offset}
        self.pub_reconf.publish(String(data=json.dumps(cmd)))
        self.pub_w.publish(Float64(data=0.0 if offset is None else offset))

    def narrow(self):
        t0 = self.now()
        while self.now() - t0 < 30.0:
            self.set_width(-0.12)
            self.spin(0.3)
            if self.width is not None and self.now() - self.width_t < 1.0 and self.width <= TRACK_NARROW_MAX:
                return True
        return False

    def scan_points(self, frame):
        """scan points as an (n, 2) array in `frame`."""
        s = self.scan
        if s is None:
            return np.zeros((0, 2))
        p = self.pose(frame, s.header.frame_id)
        if p is None:
            return np.zeros((0, 2))
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        k = np.isfinite(r) & (r > 0.05) & (r < 4.0)
        x, y = r[k] * np.cos(a[k]), r[k] * np.sin(a[k])
        c, sn = math.cos(p[2]), math.sin(p[2])
        return np.stack([p[0] + c * x - sn * y, p[1] + sn * x + c * y], 1)

    def depth_blocked(self):
        """depth camera: something 0.08-0.6 m high in the window 0.40-0.60 m ahead of the base centre."""
        m, c = self.depth, self.cam
        if m is None or c is None or m.encoding != '32FC1':
            return False
        try:
            tf = self.tf.lookup_transform('base_footprint', m.header.frame_id, Time()).transform
        except tf2_ros.TransformException:
            return False
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[::4, :m.width:4]
        v, u = np.mgrid[0:m.height:4, 0:m.width:4]
        ok = np.isfinite(d) & (d > 0.15) & (d < 1.0)
        d = d[ok]
        p = np.stack([(u[ok] - c.k[2]) * d / c.k[0], (v[ok] - c.k[5]) * d / c.k[4], d], 1)
        x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        p = p @ rot.T + (tf.translation.x, tf.translation.y, tf.translation.z)
        k = (p[:, 0] > 0.40) & (p[:, 0] < 0.60) & (np.abs(p[:, 1]) < 0.20) & (p[:, 2] > 0.08) & (p[:, 2] < 0.6)
        return int(k.sum()) > 6

    def wall_axis(self, cx, cy, th):
        """square up to the wall: line fit of its near face (LiDAR) on both sides -> heading through the opening."""
        self.spin(0.5)
        p = self.scan_points('odom')
        if not len(p):
            return th
        u = (p[:, 0] - cx) * math.cos(th) + (p[:, 1] - cy) * math.sin(th)
        v = -(p[:, 0] - cx) * math.sin(th) + (p[:, 1] - cy) * math.cos(th)
        k = (np.abs(u) < 0.45) & (np.abs(v) > 0.2) & (np.abs(v) < 0.9)
        u, v = u[k], v[k]
        for tol in (0.2, 0.08, 0.04):       # fit, drop what is off the face (jamb sides, other objects), refit
            if len(u) < 10 or np.ptp(v) < 0.4:
                return th
            a, b = np.polyfit(v, u, 1)
            keep = np.abs(u - (a * v + b)) < tol
            u, v = u[keep], v[keep]
        if len(u) < 10 or np.ptp(v) < 0.4 or abs(a) > 0.5:
            return th
        return th - math.atan(a)

    def measure_opening(self, cx, cy, th):
        """LiDAR: nearest thing left and right of the line, in the wall's slab -> (width, centre offset) or None."""
        lefts, rights = [], []
        for _ in range(6):
            self.spin(0.25)
            p = self.scan_points('odom')
            if not len(p):
                continue
            u = (p[:, 0] - cx) * math.cos(th) + (p[:, 1] - cy) * math.sin(th)
            v = -(p[:, 0] - cx) * math.sin(th) + (p[:, 1] - cy) * math.cos(th)
            k = (np.abs(u) < 0.2) & (np.abs(v) < 0.8)
            if (v[k] > 0).any() and (v[k] < 0).any():
                lefts.append(v[k][v[k] > 0].min())
                rights.append(v[k][v[k] < 0].max())
        if len(lefts) < 3:
            return None
        left, right = float(np.median(lefts)), float(np.median(rights))
        return left - right, (left + right) / 2

    def drive_through(self, cx, cy, th):
        """straight line through the opening in odom -> None, or why it stopped."""
        t0 = self.now()
        while self.now() - t0 < 60.0:
            self.spin(0.05)
            p = self.pose('odom')
            if p is None:
                continue
            u = (p[0] - cx) * math.cos(th) + (p[1] - cy) * math.sin(th)
            v = -(p[0] - cx) * math.sin(th) + (p[1] - cy) * math.cos(th)
            rel = math.atan2(math.sin(p[2] - th), math.cos(p[2] - th))
            why = None
            if self.width is None or self.now() - self.width_t > 1.0 or self.width > TRACK_NARROW_MAX + 0.005:
                why = 'width reading lost or not narrow'
            elif abs(v) > 0.08 and u > -0.36:
                why = f'drifted {v:+.2f} m off the line'
            else:
                b = self.scan_points('base_footprint')
                if len(b) and ((b[:, 0] > 0.26) & (b[:, 0] < 0.36) & (np.abs(b[:, 1]) < 0.23)).sum() > 1:
                    why = 'something in the way'
                elif self.use_depth and self.depth_blocked():
                    why = 'something low in the way (depth camera)'
            if why:
                self.stop_robot()
                return why
            if u >= APPROACH:
                self.stop_robot()
                return None
            aligned = abs(rel) < 0.05 and abs(v) < 0.025
            du = 0.12 if aligned or u > -0.45 else 0.0
            dv = max(-0.06, min(0.06, -1.2 * v))
            m = Twist()
            m.linear.x = du * math.cos(rel) + dv * math.sin(rel)
            m.linear.y = -du * math.sin(rel) + dv * math.cos(rel)
            m.angular.z = max(-0.3, min(0.3, -1.2 * rel))
            self.pub_cmd.publish(m)
        self.stop_robot()
        return 'timeout'

    def candidate(self, goal):
        """(opening or None) when no full-width route exists but a narrow one does."""
        p = self.pose('map')
        if self.cm is None or p is None:
            return None
        dist, md = clearance_grid(self.cm)
        if route(dist, md, p[:2], goal, R_HOME) is not None:
            return None
        path = route(dist, md, p[:2], goal, R_ROUTE)
        return find_opening(dist, md, path) if sane(path, p[:2], goal) else None

    def nav(self, x, y, yaw, watch_goal=None, skip=()):
        """Nav2 goal -> ('ok' | 'failed' | 'opening', opening)."""
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        f = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=30.0)
        h = f.result() if f.done() else None
        if h is None or not h.accepted:
            return 'failed', None
        r = h.get_result_async()
        t_check = self.now()
        while rclpy.ok() and not r.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if watch_goal is not None and self.now() - t_check > 2.0:
                t_check = self.now()
                op = self.candidate(watch_goal)
                if op is not None and not any(math.dist(op[:2], s) < 0.6 for s in skip):
                    c = h.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, c, timeout_sec=10.0)
                    rclpy.spin_until_future_complete(self, r, timeout_sec=10.0)
                    return 'opening', op
        return ('ok' if r.result().status == GoalStatus.STATUS_SUCCEEDED else 'failed'), None

    def refusal(self, goal):
        """widest opening that would let a route exist (0 = none), for the report."""
        p = self.pose('map')
        if self.cm is None or p is None:
            return 0.0
        dist, md = clearance_grid(self.cm)
        for r in np.arange(R_HOME + 0.01, 0.0, -0.02):
            if sane(route(dist, md, p[:2], goal, float(r)), p[:2], goal):
                return round(2 * float(r), 2)
        return 0.0

    def serve(self, msg):
        goal = (msg.pose.position.x, msg.pose.position.y)
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rep = dict(goal=[round(goal[0], 2), round(goal[1], 2)], openings=[])
        op = self.candidate(goal)
        rejected = []
        bogus = []      # change 55: candidates that turned out not to be reachable openings; each gets one retry
        for _ in range(7):
            if op is None:
                res, op = self.nav(goal[0], goal[1], yaw, watch_goal=goal, skip=bogus)
                if res == 'ok':
                    return dict(rep, result='reached')
                if res == 'failed':
                    op = self.candidate(goal)
                    if op is None and rejected:
                        return dict(rep, result='refused', reason=rejected[-1][1])
                    if op is None:
                        w = self.refusal(goal)
                        narrow = 0 < w < OVERALL_NARROW or w == 0
                        return dict(rep, result='refused' if narrow else 'failed', widest_route_m=w,
                                    reason=f'no route for the narrowed rover ({OVERALL_NARROW} m wide)' if narrow
                                    else 'Nav2 failed')
            cx, cy, th = op
            op = None
            if any(math.dist((cx, cy), r[0]) < 0.6 for r in rejected):
                return dict(rep, result='refused', reason=rejected[-1][1])
            info = dict(at=[round(cx, 2), round(cy, 2)], heading_deg=round(math.degrees(th)))
            rep['openings'].append(info)
            self.get_logger().info(f'narrow opening at {info["at"]}, going to its front')
            res, _o = self.nav(cx - APPROACH * math.cos(th), cy - APPROACH * math.sin(th), th)
            p = self.pose('map')
            if p is None or math.dist(p[:2], (cx - APPROACH * math.cos(th), cy - APPROACH * math.sin(th))) > 0.3:
                if any(math.dist((cx, cy), s) < 0.6 for s in bogus):
                    return dict(rep, result='failed', reason='could not reach the front of the opening')
                bogus.append((cx, cy))      # often a half-mapped spot: drive on with Nav2, look again later
                continue
            mo, ob = self.pose('odom', 'map'), None
            if mo is None:
                return dict(rep, result='failed', reason='no map -> odom transform')
            c, s = math.cos(mo[2]), math.sin(mo[2])
            ox, oy, oth = mo[0] + c * cx - s * cy, mo[1] + s * cx + c * cy, th + mo[2]
            if not self.narrow():
                info['width_measured'] = self.width
                self.set_width(None)
                return dict(rep, result='refused', reason='width did not reach narrow (needs chassis_feedback)')
            info['width_measured'] = round(self.width, 3)
            oth = self.wall_axis(ox, oy, oth)
            ob = self.measure_opening(ox, oy, oth)
            need = OVERALL_NARROW + 2 * SIDE_MARGIN
            info['lidar_width_m'] = None if ob is None else round(ob[0], 3)
            if (ob is None or ob[0] < 0.3) and not any(math.dist((cx, cy), s) < 0.6 for s in bogus):
                bogus.append((cx, cy))      # nothing like an opening there (costmap noise): not a verdict yet
                self.set_width(None)
                self.spin(6.0)
                continue
            if ob is None or ob[0] < need:
                # a gap in the costmap may only be wall not seen yet: widen, look again, refuse if it comes back
                self.set_width(None)
                rejected.append(((cx, cy), f'LiDAR opening too small or unseen (need {need:.2f} m)'))
                self.spin(6.0)
                op = self.candidate(goal)
                if op is None and self.refusal(goal) >= 2 * R_HOME - 0.02:
                    continue   # a full-width route exists: Nav2
                if op is None:
                    return dict(rep, result='refused', reason=rejected[-1][1])
                continue
            ox, oy = ox - ob[1] * math.sin(oth), oy + ob[1] * math.cos(oth)
            why = self.drive_through(ox, oy, oth)
            if why:
                return dict(rep, result='failed', reason=f'stopped in the opening: {why} (width left narrow)')
            self.set_width(None)
            self.spin(6.0)
        if rejected:
            return dict(rep, result='refused', reason=rejected[-1][1])
        return dict(rep, result='failed', reason='too many openings')


def main():
    rclpy.init()
    n = NarrowGap()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
            if n.goal is not None:
                g, n.goal = n.goal, None
                out = n.serve(g)
                n.get_logger().info(json.dumps(out))
                n.pub_status.publish(String(data=json.dumps(out)))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
