"""Phase 6: Nav2 goals on the flat world via the NavigateToPose action.

Starts localization.launch.py + nav.launch.py (with slam_toolbox), sends GOALS (world coordinates, converted
to the map frame = start pose), and per goal reports result, sim time, path length, final error vs ground truth,
minimum footprint clearance to the posts and the kerb (EKF pose), collision-monitor interventions.
GOALS env: 'x,y;x,y;...' (world). MODE=edge: spawn on the 250 mm platform, goals off its edge; reports
whether the robot stayed on top (ground-truth z) and how close the footprint came to the edge.
"""
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import gt, start, stop, wrap, yaw_of  # noqa: E402
from loc_test import BOXES, POSTS  # noqa: E402

HX, HY = 0.24, 0.36           # footprint half sizes (nav2_params.yaml)
DEFAULT = '3.2,-2.5;3.2,2.2;0.0,2.6;-0.6,-1.2;2.4,0.0;-0.5,3.5;-4.5,2.0;-4.5,-2.5;0.8,-0.3;0.0,-3.5'
EDGE = '0.5,0.0;-2.5,2.5'
MODE = os.environ.get('MODE', 'flat')
GOALS = [tuple(map(float, g.split(','))) for g in os.environ.get('GOALS', EDGE if MODE == 'edge' else DEFAULT).split(';')]
TIMEOUT = float(os.environ.get('GOAL_TIMEOUT', 150))   # sim seconds per goal


def rect_dist(px, py, x, y, yaw):
    """distance from point (world) to the footprint rectangle at pose (x, y, yaw); <0 inside."""
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
    dx, dy = abs(lx) - HX, abs(ly) - HY
    return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0)


class T(Node):
    def __init__(s):
        super().__init__('nav_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.cm = []
        s.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: s.cm.append(m.action_type), 10)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')
        s.cliff = dict(msgs=0, with_points=0, max_points=0)
        s.create_subscription(PointCloud2, '/tof/cliff_points', s.on_cliff, 10)

    def on_cliff(s, m):
        s.cliff['msgs'] += 1
        if m.width:
            s.cliff['with_points'] += 1
            s.cliff['max_points'] = max(s.cliff['max_points'], m.width)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_for(s, sec):
        t0 = s.now()
        while s.now() - t0 < sec:
            rclpy.spin_once(s, timeout_sec=0.05)

    def pose(s):
        p = s.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)


def main():
    rep = dict(mode=MODE, goals=[])
    rclpy.init()
    n = T()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'localization')
    nav = start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true'], 'nav')
    try:
        t_end = time.time() + 300
        while (n.odom is None or not n.ac.server_is_ready()) and time.time() < t_end:
            n.spin_for(0.5)
        rep['up'] = dict(odom=n.odom is not None, action=n.ac.server_is_ready())
        n.spin_for(5.0)            # map, costmaps
        g0 = gt()
        o0 = n.pose()
        rep['start_gt'] = g0
        c0, s0 = math.cos(g0['yaw']), math.sin(g0['yaw'])

        def w2m(x, y):
            dx, dy = x - g0['x'], y - g0['y']
            return c0 * dx + s0 * dy, -s0 * dx + c0 * dy

        def m2w(x, y):
            return g0['x'] + c0 * x - s0 * y, g0['y'] + s0 * x + c0 * y

        for wx, wy in GOALS:
            mx, my = w2m(wx, wy)
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = n.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
            goal.pose.pose.orientation.w = 1.0           # face +x of the start frame
            n.cm.clear()
            n.cliff.update(msgs=0, with_points=0, max_points=0)
            wheel_min = 9.0
            t0 = n.now()
            fut = n.ac.send_goal_async(goal)
            while not fut.done():
                rclpy.spin_once(n, timeout_sec=0.05)
            h = fut.result()
            rec = dict(goal_world=[wx, wy], accepted=bool(h and h.accepted))
            if not rec['accepted']:
                rep['goals'].append(rec)
                continue
            res = h.get_result_async()
            path, last, minclr, edge_min = 0.0, None, {}, 9.0
            while not res.done():
                rclpy.spin_once(n, timeout_sec=0.05)
                x, y, yaw = n.pose()
                if last:
                    path += math.hypot(x - last[0], y - last[1])
                last = (x, y)
                # EKF odom pose -> world (odom = start frame; EKF and SLAM agree to cm on this world)
                wxr, wyr = m2w(x - o0[0], y - o0[1])
                wyaw = wrap(yaw + g0['yaw'])
                for name, (cx, cy, r) in POSTS.items():
                    d = rect_dist(cx, cy, wxr, wyr, wyaw) - r
                    minclr[name] = min(minclr.get(name, 9.0), d)
                x0, x1, y0, y1 = BOXES['kerb_60mm']
                corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
                # footprint-to-kerb: rectangle overlap check by sampling the kerb outline
                kd = min(rect_dist(px, py, wxr, wyr, wyaw) for px, py in corners +
                         [(x0 + (x1 - x0) * k / 6, y) for k in range(7) for y in (y0, y1)] +
                         [(x, y0 + (y1 - y0) * k / 20) for k in range(21) for x in (x0, x1)])
                minclr['kerb_60mm'] = min(minclr.get('kerb_60mm', 9.0), kd)
                if MODE == 'edge':
                    # platform top x -3.5..-1.5, y -1..1: how far the footprint corners are inside the edge
                    cc, ss = math.cos(wyaw), math.sin(wyaw)
                    for sx in (-1, 1):
                        for sy in (-1, 1):
                            px, py = wxr + cc * sx * HX - ss * sy * HY, wyr + ss * sx * HX + cc * sy * HY
                            edge_min = min(edge_min, px + 3.5, -1.5 - px, py + 1.0, 1.0 - py)
                            # wheel contact patch (module at x +-0.1403, y +-0.238, contact ~ under the axle)
                            qx = wxr + cc * sx * 0.1403 - ss * sy * 0.238
                            qy = wyr + ss * sx * 0.1403 + cc * sy * 0.238
                            wheel_min = min(wheel_min, qx + 3.5, -1.5 - qx, qy + 1.0, 1.0 - qy)
                if n.now() - t0 > TIMEOUT:
                    h.cancel_goal_async()
                    n.spin_for(2.0)
                    rec['timeout'] = True
                    break
            st = res.result().status if res.done() else None
            g = gt()
            gx, gy = g['x'], g['y']
            rec.update(status={GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                               GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(st, str(st)),
                       error_code=getattr(res.result().result, 'error_code', None) if res.done() else None,
                       time_s=round(n.now() - t0, 1), path_m=round(path, 2),
                       final_gt=[round(gx, 3), round(gy, 3), round(g['z'], 3)],
                       final_err_m=round(math.hypot(gx - wx, gy - wy), 3),
                       min_clearance_m={k: round(v, 3) for k, v in minclr.items()},
                       collision_monitor_actions=len([a for a in n.cm if a != 0]))
            if MODE == 'edge':
                rec['min_footprint_inside_edge_m'] = round(edge_min, 3)
                rec['min_wheel_inside_edge_m'] = round(wheel_min, 3)
                rec['on_platform'] = g['z'] > 0.15
                rec['final_roll_pitch_deg'] = [round(math.degrees(g['roll']), 1), round(math.degrees(g['pitch']), 1)]
                rec['cliff_points'] = dict(n.cliff)
            rep['goals'].append(rec)
            print('GOAL ' + json.dumps(rec), flush=True)
            n.spin_for(1.0)
        ok = [g for g in rep['goals'] if g.get('status') == 'SUCCEEDED']
        rep['summary'] = dict(sent=len(GOALS), succeeded=len(ok),
                              mean_time_s=round(sum(g['time_s'] for g in ok) / len(ok), 1) if ok else None)
    finally:
        try:
            n.spin_for(0.5)
        except Exception:
            pass
        stop(nav)
        stop(loc)
    print('REPORT ' + json.dumps(rep))


if __name__ == '__main__':
    main()
