"""RT gates diagnosis (RT_GATES_12DEC.md): same bring-up as nav_test.py MODE=rubicon (rough params, map = odom), then
records what the terrain stack sees: /elevation_map/cells (all fields), /global_costmap/costmap, /local_costmap/costmap,
ground-truth pose track. Snapshot at the start pose, then sends GOALS[0] and snapshots every SNAP_S sim s until the
goal ends or DIAG_GOAL_S sim s pass. Output: logs/diag_<TAG>.npz (+ a JSON summary line DIAG ...).
Env: GOALS, NAV_ARGS, SNAP_S (default 10), DIAG_GOAL_S (default 120)."""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import LOGS, TAG, gt, start, stop, wrap, yaw_of  # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
GOALS = [tuple(map(float, g.split(','))) for g in os.environ.get('GOALS', '0,0').split(';')]
NAV_ARGS = [a for a in os.environ.get('NAV_ARGS', '').split() if a]
SNAP_S = float(os.environ.get('SNAP_S', 10))
GOAL_S = float(os.environ.get('DIAG_GOAL_S', 120))


class D(Node):
    def __init__(s):
        super().__init__('rt_diag', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = s.cells = s.gcm = s.lcm = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.create_subscription(PointCloud2, '/elevation_map/cells', lambda m: setattr(s, 'cells', m), 2)
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        s.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: setattr(s, 'gcm', m), q)
        s.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(s, 'lcm', m), q)
        s.ac = ActionClient(s, NavigateToPose, '/navigate_to_pose')

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_sim(s, sec, wall=600):
        t0, w0 = s.now(), time.time()
        while s.now() - t0 < sec and time.time() - w0 < wall:
            rclpy.spin_once(s, timeout_sec=0.05)


def grid(m):
    if m is None:
        return None
    i = m.info
    return dict(data=np.array(m.data, np.int16).reshape(i.height, i.width), res=i.resolution,
                ox=i.origin.position.x, oy=i.origin.position.y)


def snap(n, out, k, label):
    g = gt()
    p = n.odom.pose.pose
    out[f'{k}_label'] = label
    out[f'{k}_gt'] = np.array([g['x'], g['y'], g['z'], g['roll'], g['pitch'], g['yaw']])
    out[f'{k}_odom'] = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])
    if n.cells is not None:
        out[f'{k}_cells'] = np.array([list(r) for r in point_cloud2.read_points(
            n.cells, field_names=('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y'))],
            float)
    for nm, gm in (('gcm', n.gcm), ('lcm', n.lcm)):
        d = grid(gm)
        if d:
            out[f'{k}_{nm}'] = d['data']
            out[f'{k}_{nm}_meta'] = np.array([d['res'], d['ox'], d['oy']])


def main():
    rclpy.init()
    n = D()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'localization')
    rough = os.path.join(LOGS, f'rough_params_{TAG}.yaml')
    subprocess.run([sys.executable, os.path.join(HERE, 'make_rough_params.py'), rough], check=True)
    tfp = start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'map', '--child-frame-id', 'odom',
                 '--ros-args', '-p', 'use_sim_time:=true'], 'maptf')
    nav = start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true', 'slam:=false',
                 f'params_file:={rough}'] + NAV_ARGS, 'nav')
    out, summ = {}, dict(snaps=[])
    try:
        w0 = time.time()
        while not (n.odom is not None and n.ac.server_is_ready()) and time.time() - w0 < 400:
            rclpy.spin_once(n, timeout_sec=0.05)
        n.spin_sim(8.0)
        g0 = gt(); o0 = [n.odom.pose.pose.position.x, n.odom.pose.pose.position.y, yaw_of(n.odom.pose.pose.orientation)]
        out['g0'] = np.array([g0['x'], g0['y'], g0['z'], g0['roll'], g0['pitch'], g0['yaw']]); out['o0'] = np.array(o0)
        snap(n, out, 's0', 'start')
        dyaw = wrap(o0[2] - g0['yaw']); c0, s0 = math.cos(dyaw), math.sin(dyaw)
        wx, wy = GOALS[0]
        dx, dy = wx - g0['x'], wy - g0['y']
        goal = NavigateToPose.Goal(); goal.pose = PoseStamped(); goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = o0[0] + c0 * dx - s0 * dy, o0[1] + s0 * dx + c0 * dy
        goal.pose.pose.orientation.w = 1.0
        fut = n.ac.send_goal_async(goal)
        while not fut.done():
            rclpy.spin_once(n, timeout_sec=0.05)
        res = fut.result().get_result_async()
        t0 = n.now(); k = 1; track = []
        while not res.done() and n.now() - t0 < GOAL_S:
            n.spin_sim(min(2.0, SNAP_S))
            g = gt(); track.append([n.now() - t0, g['x'], g['y'], g['z'], g['roll'], g['pitch'], g['yaw']])
            if n.now() - t0 >= k * SNAP_S:
                snap(n, out, f's{k}', f't{k * SNAP_S:.0f}')
                k += 1
        out['track'] = np.array(track)
        summ['goal_done'] = res.done()
        summ['status'] = res.result().status if res.done() else None
        snap(n, out, f's{k}', 'end')
        summ['snaps'] = k + 1
    finally:
        np.savez_compressed(os.path.join(LOGS, f'diag_{TAG}.npz'), **out)
        print('DIAG ' + json.dumps(summ), flush=True)
        stop(nav); stop(loc); stop(tfp)


if __name__ == '__main__':
    main()
