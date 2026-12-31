#!/usr/bin/env python3
"""Why does the planner refuse the gap? Robot spawned 2.4 m before it; dump costmap, plan, switch layers off."""
import json, os, subprocess, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'planning'))
from common import start, stop, gt

GAPX = float(os.environ.get('GAPX', 2.5))

def main():
    rclpy.init()
    n = Node('probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    got = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(Costmap, '/global_costmap/costmap_raw', lambda m: got.__setitem__('cm', m), latched)
    n.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('map', m), latched)
    n.create_subscription(PolygonStamped, '/global_costmap/published_footprint', lambda m: got.__setitem__('fp', m), 5)
    ac = ActionClient(n, ComputePathToPose, '/compute_path_to_pose')
    clr = n.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
    pw = n.create_publisher(Float64, '/track_width_offset', 10)
    def spin(sec):
        w0 = time.time()
        while time.time() - w0 < sec: rclpy.spin_once(n, timeout_sec=0.1)
    procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'loc'),
             start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true'], 'nav')]
    try:
        w0 = time.time()
        while not ('cm' in got and ac.server_is_ready()) and time.time() - w0 < 300: spin(0.5)
        spin(20)
        drive = os.environ.get('DRIVE', '')
        if drive:
            nac = ActionClient(n, NavigateToPose, '/navigate_to_pose'); nac.wait_for_server(timeout_sec=120)
            for d in drive.split(';'):
                g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
                g.pose.pose.position.x, g.pose.pose.position.y = map(float, d.split(',')); g.pose.pose.orientation.w = 1.0
                f = nac.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=60)
                r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=600)
                w = gt(); print('DROVE ' + json.dumps(dict(goal=d, gt=[round(w['x'], 2), round(w['y'], 2), round(w['yaw'], 3)])), flush=True)
            spin(20)
        def window(grid, res, ox, oy, w, h, data, sym):
            a = np.array(data).reshape(h, w)
            # rows: y from +0.6 down to -0.6 ; cols: x 1.8 .. 3.0 ahead (gap wall spans 2.4..2.6 ahead)
            for y in np.arange(0.575, -0.6, -0.05):
                line = ''
                for x in np.arange(GAPX - 0.475, GAPX + 0.5, 0.05):
                    i, j = int((x - ox) / res), int((y - oy) / res)
                    line += sym(a[j, i]) if 0 <= i < w and 0 <= j < h else ' '
                print(f'{y:+.2f} {line}')
        csym = lambda v: '?' if v == 255 else '#' if v == 254 else 'x' if v == 253 else '.' if v == 0 else str(min(9, v // 28))
        def report(tag):
            m = got['cm']; md = m.metadata
            print(f'--- {tag}: costmap (#=lethal x=inscribed(blocked) .=free digits=inflation)', flush=True)
            window(m, md.resolution, md.origin.position.x, md.origin.position.y, md.size_x, md.size_y, m.data, csym)
            g = ComputePathToPose.Goal(); g.use_start = False; g.planner_id = 'GridBased'
            g.goal.header.frame_id = 'map'; g.goal.pose.position.x = GAPX + 2.5; g.goal.pose.orientation.w = 1.0
            f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=60)
            r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=60)
            p = r.result().result
            ys = [round(q.pose.position.y, 2) for q in p.path.poses if GAPX - 0.2 < q.pose.position.x < GAPX + 0.2]
            fp = got.get('fp')
            ext = None
            if fp: ys2 = [q.y for q in fp.polygon.points]; xs2 = [q.x for q in fp.polygon.points]; ext = [round(max(xs2) - min(xs2), 2), round(max(ys2) - min(ys2), 2)]
            print('PLAN ' + json.dumps(dict(tag=tag, error=p.error_code, poses=len(p.path.poses), y_in_gap=ys[:6], footprint_xy=ext)), flush=True)
        def reclear():
            clr.call_async(ClearEntireCostmap.Request()); spin(30)
        report('all layers')
        if 'map' in got:
            m = got['map']; i = m.info
            print('--- slam map (#=occupied .=free ?=unknown)')
            window(m, i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height, m.data,
                   lambda v: '?' if v < 0 else '#' if v > 50 else '.')
        for layer in os.environ.get('LAYERS_OFF', 'terrain_layer,static_layer').split(','):
            r = subprocess.run(['ros2', 'param', 'set', '/global_costmap/global_costmap', f'{layer}.enabled', 'false'],
                               capture_output=True, text=True, timeout=60)
            print(f'DISABLE {layer}: {r.stdout.strip()}', flush=True)
            reclear(); report(f'without {layer} (and those above)')
    finally:
        for p in reversed(procs): stop(p)
        rclpy.shutdown()
main()
