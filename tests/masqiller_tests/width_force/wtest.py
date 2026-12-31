#!/usr/bin/env python3
"""Command width targets through /track_width_offset and record what the joints reach. args: out.json"""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

rclpy.init(); n = Node('wtest', parameter_overrides=[Parameter('use_sim_time', value=True)])
w = {}
def js(m):
    for nm, p in zip(m.name, m.position):
        if nm in ('width_left_joint', 'width_right_joint'): w[nm[6]] = p
n.create_subscription(JointState, '/joint_states', js, 20)
pw = n.create_publisher(Float64, '/track_width_offset', 10)
pv = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def run(target, vx, dur):
    t0 = now(); wall = time.time(); last = 0.0; reach = None; start = dict(w)
    while now() - t0 < dur and time.time() - wall < 240:
        rclpy.spin_once(n, timeout_sec=0.02)
        t = now()
        if t - last >= 0.1:
            last = t
            pw.publish(Float64(data=float(target)))
            tw = Twist(); tw.linear.x = float(vx); pv.publish(tw)
        if reach is None and len(w) == 2 and all(abs(v - target) < 0.005 for v in w.values()):
            reach = round(t - t0, 2)
    pv.publish(Twist())
    return dict(target=target, vx=vx, start=start, end={k: round(v, 4) for k, v in w.items()},
                err_mm=round(1000 * max(abs(v - target) for v in w.values()), 1) if len(w) == 2 else None,
                reach_s=reach, sim_s=round(now() - t0, 1))
end = time.time() + 120
while len(w) < 2 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
res = [run(0.0, 0.0, 3.0)]
for tgt in (-0.12, 0.108, 0.0): res.append(run(tgt, 0.0, 9.0))            # standing
for tgt, v in ((-0.12, 0.12), (0.108, -0.12), (0.0, 0.12)): res.append(run(tgt, v, 9.0))   # slowly driving
for r in res: print(json.dumps(r))
json.dump(res, open(sys.argv[1], 'w'), indent=1)
