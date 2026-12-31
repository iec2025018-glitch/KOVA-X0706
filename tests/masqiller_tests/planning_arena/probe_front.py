#!/usr/bin/env python3
"""Change 55: what sees a thin pole / low block DEAD AHEAD? /scan hits, local costmap lethal, narrow_gap's depth check."""
import json, math, os, subprocess, sys
import numpy as np, rclpy
from nav2_msgs.msg import Costmap
from rclpy.parameter import Parameter
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'planning'))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
from common import start, stop
os.environ['MASQ_GAP_DEPTH'] = 'true'
import narrow_gap as ng

def gz(srv, typ, req):
    r = subprocess.run(['gz', 'service', '-s', f"/world/{os.environ['WORLD']}/{srv}", '--reqtype', typ, '--reptype',
                        'gz.msgs.Boolean', '--timeout', '15000', '--req', req], capture_output=True, text=True)
    return 'true' in r.stdout

rclpy.init()
procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'loc'),
         start(['ros2', 'launch', 'masqiller_navigation', 'nav.launch.py', 'sim:=true'], 'nav')]
try:
    n = ng.NarrowGap(); n.set_parameters([Parameter('use_sim_time', value=True)])
    cm = {}
    n.create_subscription(Costmap, '/local_costmap/costmap_raw', lambda m: cm.__setitem__('m', m), 5)
    for _ in range(600):
        n.spin(0.5)
        if n.scan is not None and n.pose('odom') is not None and 'm' in cm and n.depth is not None: break
    n.spin(8.0)

    def lethal(x, y, rad):
        md = cm['m'].metadata
        a = np.array(cm['m'].data, np.uint8).reshape(md.size_y, md.size_x)
        yy, xx = np.mgrid[0:md.size_y, 0:md.size_x]
        wx = md.origin.position.x + (xx + 0.5) * md.resolution; wy = md.origin.position.y + (yy + 0.5) * md.resolution
        return int(((a == 254) & ((wx - x) ** 2 + (wy - y) ** 2 < rad ** 2)).sum())

    def scan_hits(dist):
        out = []
        for _ in range(8):
            n.spin(0.25); b = n.scan_points('base_footprint')
            out.append(int(((np.abs(b[:, 0] - dist) < 0.07) & (np.abs(b[:, 1]) < 0.07)).sum()) if len(b) else 0)
        return float(np.median(out))
    k = 0
    for label, geo, h in (('low_block_h0.25', '<box><size>0.06 0.10 0.25</size></box>', 0.25),
                          ('thin_pole_d30_h0.6', '<cylinder><radius>0.015</radius><length>0.6</length></cylinder>', 0.6)):
        for dist in (1.5, 0.75, 0.55):
            k += 1; name = f'probe{k}'
            p = n.pose('odom'); ox, oy = p[0] + dist * math.cos(p[2]), p[1] + dist * math.sin(p[2])
            before = lethal(ox, oy, 0.1)
            sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><link name='l'><collision name='c'><geometry>{geo}</geometry></collision>"
                   f"<visual name='v'><geometry>{geo}</geometry></visual></link></model></sdf>")
            ok = gz('create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}" pose: {{position: {{x: {dist} y: 0 z: {h / 2}}}}}')
            n.spin(5.0)
            hits = scan_hits(dist)
            rec = dict(obj=label, ahead_m=dist, spawned=ok, scan_points=hits, costmap_lethal_cells=lethal(ox, oy, 0.1),
                       lethal_before=before, depth_check=n.depth_blocked() if dist < 0.6 else None)
            print('PROBE ' + json.dumps(rec), flush=True)
            gz('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL'); n.spin(5.0)
    print('PROBE ' + json.dumps(dict(obj='nothing', depth_check=n.depth_blocked())), flush=True)
finally:
    for p in reversed(procs): stop(p)
    rclpy.shutdown()
