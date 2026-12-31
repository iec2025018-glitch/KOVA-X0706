#!/usr/bin/env python3
"""Run inside planning/harness.sh: what the /scan sees 0.7 m ahead (diagnoses narrow_gap's opening measurement)."""
import math, os, sys
import numpy as np, rclpy
from rclpy.parameter import Parameter
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'planning'))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_navigation/scripts'))
from common import start, stop
import narrow_gap as ng
rclpy.init()
p = start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true'], 'loc')
try:
    n = ng.NarrowGap(); n.set_parameters([Parameter('use_sim_time', value=True)])
    for _ in range(200):
        n.spin(0.5)
        if n.scan is not None and n.pose('odom') is not None: break
    n.spin(5.0)
    o = n.pose('odom')
    cx, cy = o[0] + 0.72 * math.cos(o[2]), o[1] + 0.72 * math.sin(o[2])
    print('MEASURE', n.measure_opening(cx, cy, o[2]), 'frame', n.scan.header.frame_id)
    b = n.scan_points('base_footprint')
    s = b[(b[:, 0] > 0.2) & (b[:, 0] < 1.2) & (np.abs(b[:, 1]) < 0.8)]
    for x, y in sorted(s.tolist(), key=lambda q: q[1])[::2]:
        print(f'PT x={x:.2f} y={y:+.2f}')
finally:
    stop(p); rclpy.shutdown()
