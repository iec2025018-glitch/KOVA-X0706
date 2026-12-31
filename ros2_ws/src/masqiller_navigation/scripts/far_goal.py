#!/usr/bin/env python3
"""Opt-in: goals beyond the rolling 20 x 20 m global costmap (nav.launch.py far_goals:=true / MASQ_FAR_GOALS).

Send goals to /far_goal/goal (PoseStamped, map); result on /far_goal/status (JSON). Nav2 rejects goals outside its
window (> 10 m from the robot), so this node feeds it intermediate waypoints ~7 m ahead towards the goal and swaps in
the next one before the robot arrives (no stop). Within 8 m the real goal is sent. A waypoint on a lethal cell, or one
Nav2 cannot reach, is replaced by one turned left / right. It only looks as far as the window: a dead end longer than
that is not solved (it gives up after 6 failures or 3 waypoints without getting closer).
"""
import json
import math

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String

DIRECT = 8.0    # m: closer than this the real goal is inside the window
STEP = 7.0      # m to an intermediate waypoint
SWAP = 2.5      # m from the waypoint: send the next one
TURNS = [0, 20, -20, 40, -40, 60, -60, 80, -80, 100, -100]   # deg off the straight line


class FarGoal(Node):
    def __init__(self):
        super().__init__('far_goal')
        self.cm = self.goal = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda m: setattr(self, 'cm', m), latched)
        self.create_subscription(PoseStamped, '/far_goal/goal', lambda m: setattr(self, 'goal', m), 5)
        self.pub = self.create_publisher(String, '/far_goal/status', latched)
        self.ac = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform.translation
        except tf2_ros.TransformException:
            return None
        return t.x, t.y

    def cost(self, x, y):
        if self.cm is None:
            return 255
        md = self.cm.metadata
        i, j = int((y - md.origin.position.y) / md.resolution), int((x - md.origin.position.x) / md.resolution)
        return self.cm.data[i * md.size_x + j] if 0 <= i < md.size_y and 0 <= j < md.size_x else 255

    def waypoint(self, p, goal, bad):
        """first free, not yet failed point ~STEP m from p, smallest turn off the line first."""
        line = math.atan2(goal[1] - p[1], goal[0] - p[0])
        for turn in TURNS:
            for r in (STEP, STEP - 1.5, STEP - 3.0):
                a = line + math.radians(turn)
                w = (p[0] + r * math.cos(a), p[1] + r * math.sin(a))
                c = self.cost(*w)
                if (c < 200 or c == 255) and all(math.dist(w, b) > 1.5 for b in bad):
                    return w
        return None

    def send(self, xy, yaw):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(xy[0]), float(xy[1])
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        f = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f, timeout_sec=30.0)
        h = f.result() if f.done() else None
        return h.get_result_async() if h is not None and h.accepted else None

    def serve(self, msg):
        goal = (msg.pose.position.x, msg.pose.position.y)
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rep = dict(goal=[round(goal[0], 2), round(goal[1], 2)], waypoints=[])
        bad, fails, stale, best = [], 0, 0, 1e9
        while rclpy.ok():
            p = self.pose()
            if p is None:
                return dict(rep, result='failed', reason='no map -> base_footprint transform')
            d = math.dist(p, goal)
            final = d <= DIRECT
            stale = 0 if d < best - 1.0 else stale + 1
            best = min(best, d)
            if not final and stale > 3:
                return dict(rep, result='failed', reason=f'not getting closer (best {best:.1f} m from the goal)')
            w = goal if final else self.waypoint(p, goal, bad)
            if w is None:
                return dict(rep, result='failed', reason='no free waypoint towards the goal')
            rep['waypoints'].append([round(w[0], 2), round(w[1], 2)])
            self.get_logger().info(f'{"goal" if final else "waypoint"} {rep["waypoints"][-1]}, {d:.1f} m to go')
            r = self.send(w, yaw if final else math.atan2(w[1] - p[1], w[0] - p[0]))
            swapped = False
            while r is not None and rclpy.ok() and not r.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                p = self.pose()
                if not final and p is not None and (math.dist(p, w) < SWAP or math.dist(p, goal) <= DIRECT - 0.5):
                    swapped = True    # the next goal pre-empts this one in bt_navigator
                    break
            if swapped:
                continue
            if r is not None and r.done() and r.result().status == GoalStatus.STATUS_SUCCEEDED:
                if final:
                    return dict(rep, result='reached')
                continue
            fails += 1
            bad.append(w)
            if final or fails >= 6:
                return dict(rep, result='failed', reason='Nav2 failed' + (' on the last leg' if final else ' 6 times'))


def main():
    rclpy.init()
    n = FarGoal()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.1)
            if n.goal is not None:
                g, n.goal = n.goal, None
                out = n.serve(g)
                n.get_logger().info(json.dumps(out))
                n.pub.publish(String(data=json.dumps(out)))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
