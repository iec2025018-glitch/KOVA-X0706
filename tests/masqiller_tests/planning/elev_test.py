"""B4 elevation-map accuracy vs the Gazebo ground (static boxes of the world SDF).

Starts localization.launch.py (EKF, odom -> base_footprint) + terrain.launch.py (elevation_mapper.py), drives a
straight profile with /cmd_vel (no Nav2), and at the end compares every known map cell with the ground-truth
height (sdf_ground.py). odom = the start pose of base_footprint (ground truth at start), so
    expected map height = world height - start z (model frame = base_footprint).
Errors are reported for all cells, for cells away from vertical edges (GT 3x3 neighbourhood range < 1 cm,
the 2.5D map cannot represent a vertical face), and per object (median height of cells on the object's top).
Step detection: first time the step layer marks >= 3 cells >= step_lethal within 0.1 m of an object's up-edge
line x = EDGE_X, and the robot-front distance to that edge then.
Env: DRIVE 'vx,vy,seconds;...' (default 0.2,0,15), EDGE_X (default 1.0), OBJECTS 'name,name' (report filter)
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import gt, start, stop, TAG, LOGS  # noqa: E402
from sdf_ground import Ground  # noqa: E402

DRIVE = [tuple(map(float, s.split(','))) for s in os.environ.get('DRIVE', '0.2,0,15').split(';')]
EDGE_X = float(os.environ.get('EDGE_X', 1.0))
STEP_LETHAL = 0.05
FIELDS = ('x', 'y', 'z', 'variance', 'slope_deg', 'step_m', 'rough_m', 'grad_x', 'grad_y')


def cloud_np(m):
    return np.frombuffer(m.data, dtype=np.float32).reshape(-1, len(FIELDS)).astype(np.float64)


class T(Node):
    def __init__(s):
        super().__init__('elev_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.odom = None
        s.cells = None
        s.ncells = 0
        s.stats = None
        s.on_cells_cb = None
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(s, 'odom', m), 20)
        s.create_subscription(PointCloud2, '/elevation_map/cells', s.on_cells, 2)
        s.create_subscription(String, '/elevation_map/stats', lambda m: setattr(s, 'stats', json.loads(m.data)), 2)
        s.pub = s.create_publisher(Twist, '/cmd_vel', 10)

    def on_cells(s, m):
        s.cells = m
        s.ncells += 1
        if s.on_cells_cb:
            s.on_cells_cb(m)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def spin_for(s, sec, cmd=None):
        t0 = s.now()
        while s.now() - t0 < sec:
            if cmd is not None:
                tw = Twist()
                tw.linear.x, tw.linear.y = cmd
                s.pub.publish(tw)
            rclpy.spin_once(s, timeout_sec=0.05)


def stats_of(e):
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return None
    a = np.abs(e)
    return dict(n=int(len(e)), mean=round(float(e.mean()), 4), median_abs=round(float(np.median(a)), 4),
                rmse=round(float(np.sqrt((e * e).mean())), 4), p95_abs=round(float(np.percentile(a, 95)), 4),
                max_abs=round(float(a.max()), 4), within_2cm=round(float((a <= 0.02).mean()), 4))


def main():
    rep = dict(tag=TAG, drive=DRIVE)
    ground = Ground(os.environ['WORLD_SDF'])
    rclpy.init()
    n = T()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    loc = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true', 'tof:=false'],
                'localization')
    ter = start(['ros2', 'launch', 'masqiller_navigation', 'terrain.launch.py', 'sim:=true', 'footprint:=false'],
                'terrain')
    try:
        t_end = time.time() + 240
        while (n.odom is None or n.cells is None) and time.time() < t_end:
            n.spin_for(0.5)
        rep['up'] = dict(odom=n.odom is not None, cells=n.cells is not None)
        g0 = gt()
        rep['start_gt'] = g0
        c0, s0 = math.cos(g0['yaw']), math.sin(g0['yaw'])

        def o2w(x, y):
            return g0['x'] + c0 * x - s0 * y, g0['y'] + s0 * x + c0 * y

        det = {}

        def robot_world():
            """EKF pose -> world (no gz call here: a blocking `gz model -p` inside the /cmd_vel loop trips the
            driver's 0.5 s cmd timeout)."""
            o = n.odom.pose.pose.position
            return o2w(o.x, o.y)

        def on_cells(m):
            a = cloud_np(m)
            wx, wy = o2w(a[:, 0], a[:, 1])
            near = (np.abs(wx - EDGE_X) < 0.1) & (a[:, 5] >= STEP_LETHAL)
            if not near.any():
                return
            _, who = ground.height(wx[near], wy[near], return_name=True)
            _, far_who = ground.height(wx[near] + 0.08, wy[near], return_name=True)
            for names in (who, far_who):
                for name in set(names) - {''} - set(det):
                    if np.sum(names == name) >= 3:
                        rx, _ = robot_world()
                        det[name] = dict(t=round(n.now(), 2), robot_x_ekf=round(rx, 3),
                                         front_to_edge_m=round(EDGE_X - (rx + 0.24), 3))
        n.on_cells_cb = on_cells
        n.spin_for(3.0)
        perf, zlog = [], []
        for vx, vy, sec in DRIVE:
            t0 = n.now()
            while n.now() - t0 < sec:
                n.spin_for(0.5, (vx, vy))
                if n.stats:
                    perf.append((n.stats.get('fuse_ms', 0), n.stats.get('layers_ms', 0)))
                    rx, ry = robot_world()
                    # GT base z ~ ground surface under the base centre (base_footprint lies on the ground)
                    zg = float(ground.height(np.array([rx]), np.array([ry]))[0]) - g0['z']
                    zlog.append((round(n.now(), 2), round(rx, 3), n.stats.get('base_z'), round(zg, 4),
                                 n.stats.get('z_source')))
        n.spin_for(2.0, (0.0, 0.0))
        n.spin_for(2.0)
        n.on_cells_cb = None
        g1 = gt()
        rep['end_gt'] = g1
        o = n.odom.pose.pose.position
        ex, ey = o2w(o.x, o.y)
        rep['odom_end_err_m'] = round(math.hypot(ex - g1['x'], ey - g1['y']), 3)
        rep['mapper_stats'] = n.stats
        ze = np.array([z - g for _, _, z, g, _ in zlog if z is not None])
        rep['base_z_err'] = dict(n=len(ze), max_abs=round(float(np.abs(ze).max()), 4) if len(ze) else None,
                                 final=round(float(ze[-1]), 4) if len(ze) else None,
                                 z_source_map_frac=round(sum(1 for r in zlog if r[4] == 'map') / max(len(zlog), 1), 2),
                                 series=zlog[::4])
        if perf:
            p = np.array(perf)
            rep['mapper_ms'] = dict(fuse_mean=round(float(p[:, 0].mean()), 1), fuse_max=round(float(p[:, 0].max()), 1),
                                    layers_mean=round(float(p[:, 1].mean()), 1), layers_max=round(float(p[:, 1].max()), 1))
        a = cloud_np(n.cells)
        wx, wy = o2w(a[:, 0], a[:, 1])
        hz = a[:, 2] + g0['z']                    # map height in world z
        gh, who = ground.height(wx, wy, return_name=True)
        r = 0.05
        nb = np.stack([ground.height(wx + dx * r, wy + dy * r) for dx in (-1, 0, 1) for dy in (-1, 0, 1)])
        edge = (nb.max(0) - nb.min(0)) > 0.01
        err = hz - gh
        rep['cells'] = int(len(a))
        rep['height_err_all'] = stats_of(err)
        rep['height_err_off_edges'] = stats_of(err[~edge])
        rep['height_err_edges'] = stats_of(err[edge])
        rng = np.hypot(wx - g1['x'], wy - g1['y'])
        rep['height_err_off_edges_by_range'] = {
            f'{lo}-{hi}m': stats_of(err[(~edge) & (rng >= lo) & (rng < hi)]) for lo, hi in ((0, 1), (1, 2), (2, 3), (3, 5))}
        objs = {}
        for name in sorted(set(who) - {''}):
            m = (who == name) & ~edge
            if m.sum() < 5:
                continue
            e = err[m]
            objs[name] = dict(cells=int(m.sum()), gt_mean_h=round(float(gh[m].mean()), 4),
                              map_mean_h=round(float(hz[m].mean()), 4), err=stats_of(e),
                              slope_deg_median=round(float(np.nanmedian(a[m, 4])), 2),
                              step_m_max=round(float(np.nanmax(a[(who == name), 5])), 3))
        floor = (who == '') & ~edge
        objs['floor'] = dict(cells=int(floor.sum()), err=stats_of(err[floor]),
                             slope_deg_p95=round(float(np.nanpercentile(a[floor, 4], 95)), 2) if floor.any() else None,
                             step_m_p99=round(float(np.nanpercentile(a[floor, 5], 99)), 3) if floor.any() else None,
                             false_lethal_steps=int(np.sum(a[floor, 5] >= STEP_LETHAL)))
        rep['objects'] = objs
        rep['step_detection'] = det
        np.savez_compressed(os.path.join(LOGS, f'cells_{TAG}.npz'), cells=a, wx=wx, wy=wy, gh=gh, edge=edge,
                            g0=np.array([g0['x'], g0['y'], g0['z'], g0['yaw']]))
    finally:
        try:
            n.spin_for(0.3)
        except Exception:
            pass
        stop(ter)
        stop(loc)
    print('REPORT ' + json.dumps(rep), flush=True)


if __name__ == '__main__':
    main()
