"""B2 re-run (planning/, domain 88): same test as ../nav/slam_test.py, now with the RPLIDAR A1M8 /scan (mount v2).

Phase 5: slam_toolbox online async on the flat world; drive a loop around all obstacles, save the map, score it.

Spawn (0, -3.5) yaw 0. The loop (world coordinates) circles the platform, both posts and the kerb and returns to
the start; the robot turns to face each leg (rotation in place at the corners) so scan matching sees rotation.
Score: final SLAM pose vs ground truth (and EKF odom vs ground truth), occupied cells at the known obstacles,
single clean cluster per post (a doubled post = a loop that did not close), occupied cells far from any object.
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import gt, start, stop, wrap, yaw_of  # noqa: E402
from loc_test import BOXES, POSTS  # noqa: E402

if os.environ.get('WALLED') == '1':      # flat_walled.sdf: perimeter walls + 3 boxes (x0, x1, y0, y1)
    BOXES = dict(BOXES)
    for n, (cx, cy, sx, sy) in dict(wall_n=(-0.5, 5.0, 13.0, 0.1), wall_s=(-0.5, -5.5, 13.0, 0.1),
                                    wall_w=(-7.0, -0.25, 0.1, 10.5), wall_e=(6.0, -0.25, 0.1, 10.5),
                                    box_a=(5.3, 0.5, 0.4, 1.2), box_b=(-6.3, -4.5, 0.6, 0.6),
                                    box_c=(-2.0, 4.4, 1.0, 0.4)).items():
        BOXES[n] = (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)

SPAWN = (float(os.environ.get('SX', 0.0)), float(os.environ.get('SY', -3.5)), 0.0)
LOOP = [(4.0, -3.5), (4.0, 3.0), (-5.0, 3.0), (-5.0, -3.5), (0.0, -3.5)]
MAPDIR = os.path.expanduser('~/swerve_metrics/maps')
MAPNAME = os.environ.get('MAPNAME', 'flat_slam')


def w2l(x, y):
    """world -> start frame (odom / map origin = spawn pose)."""
    c, s = math.cos(SPAWN[2]), math.sin(SPAWN[2])
    dx, dy = x - SPAWN[0], y - SPAWN[1]
    return c * dx + s * dy, -s * dx + c * dy


class T(Node):
    def __init__(s):
        super().__init__('slam_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.odom = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.map = None
        s.create_subscription(OccupancyGrid, '/map', lambda m: setattr(s, 'map', m),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                         reliability=ReliabilityPolicy.RELIABLE))
        s.tfb = Buffer()
        s.tfl = TransformListener(s.tfb, s)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def pub(s, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        s.cmd.publish(t)

    def spin_for(s, sec):
        t0 = s.now()
        while s.now() - t0 < sec:
            s.pub()
            rclpy.spin_once(s, timeout_sec=0.02)

    def pose(s):
        p = s.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def map_pose(s):
        try:
            tf = s.tfb.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation)

    def turn_to(s, yaw, tmax=30):
        t0 = s.now()
        while s.now() - t0 < tmax:
            rclpy.spin_once(s, timeout_sec=0.02)
            e = wrap(yaw - s.pose()[2])
            if abs(e) < 0.02:
                break
            s.pub(wz=max(-0.5, min(0.5, 1.5 * e)))
        s.spin_for(1.0)

    def go_to(s, gx, gy, v=0.35, tmax=120):
        """odom-frame waypoint, holonomic P control in the body frame (heading held)."""
        t0 = s.now()
        while s.now() - t0 < tmax:
            rclpy.spin_once(s, timeout_sec=0.02)
            x, y, yaw = s.pose()
            dx, dy = gx - x, gy - y
            d = math.hypot(dx, dy)
            if d < 0.05:
                break
            sp = min(v, 0.8 * d + 0.05)
            c, sn = math.cos(yaw), math.sin(yaw)
            s.pub(sp * (c * dx + sn * dy) / d, sp * (-sn * dx + c * dy) / d)
        s.spin_for(1.0)


def score_map(m):
    info = m.info
    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
    oyaw = yaw_of(info.origin.orientation)
    g = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)
    occ = np.argwhere(g >= 65)       # (row, col)
    # cell centres -> start frame (map frame == start frame) -> world
    mx = ox + (occ[:, 1] + 0.5) * res
    my = oy + (occ[:, 0] + 0.5) * res
    c, s = math.cos(SPAWN[2]), math.sin(SPAWN[2])
    wx, wy = SPAWN[0] + c * mx - s * my, SPAWN[1] + s * mx + c * my
    out = dict(size=[info.width, info.height], resolution=res, occupied=int(len(occ)),
               free=int((g == 0).sum()), unknown=int((g < 0).sum()), oyaw=oyaw)
    for n, (cx, cy, r) in POSTS.items():
        d = np.hypot(wx - cx, wy - cy)
        near = d < 0.5
        out[n] = dict(cells_within_0p5m=int(near.sum()),
                      centroid_err_m=round(float(math.hypot(wx[near].mean() - cx, wy[near].mean() - cy)), 3)
                      if near.any() else None,
                      spread_m=round(float(np.sqrt(np.var(wx[near]) + np.var(wy[near]))), 3) if near.any() else None,
                      max_dist_m=round(float(d[near].max()), 3) if near.any() else None)
    for n, (x0, x1, y0, y1) in BOXES.items():
        dx = np.maximum(np.maximum(x0 - wx, 0), wx - x1)
        dy = np.maximum(np.maximum(y0 - wy, 0), wy - y1)
        inside = (dx == 0) & (dy == 0)
        d = np.where(inside, np.minimum.reduce([wx - x0, x1 - wx, wy - y0, y1 - wy]), np.hypot(dx, dy))
        # outline coverage: sample the box edge every 5 cm, an occupied cell within 0.1 m counts
        pts = [(x, y0) for x in np.arange(x0, x1, 0.05)] + [(x, y1) for x in np.arange(x0, x1, 0.05)] + \
              [(x0, y) for y in np.arange(y0, y1, 0.05)] + [(x1, y) for y in np.arange(y0, y1, 0.05)]
        cov = [bool((np.hypot(wx - px, wy - py) < 0.1).any()) for px, py in pts]
        out[n] = dict(cells_within_0p15m=int((d < 0.15).sum()), outline_coverage=round(float(np.mean(cov)), 3))
    # occupied cells far from any known object
    dmin = np.full(len(wx), 1e9)
    for cx, cy, r in POSTS.values():
        dmin = np.minimum(dmin, np.abs(np.hypot(wx - cx, wy - cy) - r))
    for x0, x1, y0, y1 in BOXES.values():
        dx = np.maximum(np.maximum(x0 - wx, 0), wx - x1)
        dy = np.maximum(np.maximum(y0 - wy, 0), wy - y1)
        dmin = np.minimum(dmin, np.hypot(dx, dy))
    out['occupied_far_from_objects_0p2m'] = int((dmin > 0.2).sum())
    far = dmin > 0.2
    if far.any():
        out['far_examples_world'] = [[round(float(a), 2), round(float(b), 2)] for a, b in
                                     list(zip(wx[far], wy[far]))[:15]]
    return out


def main():
    rep = {}
    rclpy.init()
    n = T()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'localization')
    slam = start(['ros2', 'launch', 'masqiller_navigation', 'slam.launch.py', 'sim:=true'], 'slam')
    try:
        t_end = time.time() + 180
        while (n.odom is None or n.map is None or n.map_pose() is None) and time.time() < t_end:
            n.spin_for(0.5)
        rep['up'] = dict(odom=n.odom is not None, map=n.map is not None, map_tf=n.map_pose() is not None)
        n.spin_for(2.0)
        g0 = gt()
        rep['start_gt'] = g0
        rep['start_odom'] = [round(v, 4) for v in n.pose()]
        global SPAWN
        SPAWN = (g0['x'], g0['y'], g0['yaw'])     # odom/map origin = the robot pose when the EKF started
        t0 = n.now()
        legs = []
        for wx, wy in LOOP:
            gx, gy = w2l(wx, wy)
            x, y, _ = n.pose()
            n.turn_to(math.atan2(gy - y, gx - x))
            n.go_to(gx, gy)
            g = gt()
            gl = w2l(g['x'], g['y'])
            mp = n.map_pose()
            od = n.pose()
            legs.append(dict(target_world=[wx, wy], gt_world=[round(g['x'], 3), round(g['y'], 3)],
                             odom_err_m=round(math.hypot(od[0] - gl[0], od[1] - gl[1]), 3),
                             slam_err_m=round(math.hypot(mp[0] - gl[0], mp[1] - gl[1]), 3) if mp else None,
                             slam_yaw_err_deg=round(math.degrees(wrap(mp[2] - wrap(g['yaw'] - SPAWN[2]))), 2) if mp else None,
                             odom_yaw_err_deg=round(math.degrees(wrap(od[2] - wrap(g['yaw'] - SPAWN[2]))), 2)))
        rep['legs'] = legs
        rep['loop_time_s'] = round(n.now() - t0, 1)
        n.turn_to(0.0)
        n.spin_for(6.0)        # > map_update_interval: let the final map publish
        rep['map'] = score_map(n.map)
        os.makedirs(MAPDIR, exist_ok=True)
        rc = os.system(f'timeout 60 ros2 run nav2_map_server map_saver_cli -f {MAPDIR}/{MAPNAME} '
                       f'--ros-args -p use_sim_time:=true -p save_map_timeout:=20.0 > /dev/null 2>&1')
        rep['map_saved'] = dict(rc=rc, files=sorted(f for f in os.listdir(MAPDIR) if f.startswith(MAPNAME)))
        os.system(f"timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "
                  f"\"{{filename: '{MAPDIR}/{MAPNAME}'}}\" > /dev/null 2>&1")
    finally:
        try:
            n.spin_for(0.5)
        except Exception:
            pass
        stop(slam)
        stop(loc)
    print('REPORT ' + json.dumps(rep))


if __name__ == '__main__':
    main()
