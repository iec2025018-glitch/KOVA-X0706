#!/usr/bin/env python3
"""Command width targets through /track_width_offset and record what the joints reach. args: out.json"""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, Float64MultiArray, String

rclpy.init(); n = Node('wtest', parameter_overrides=[Parameter('use_sim_time', value=True)])
w = {}
def js(m):
    for nm, p in zip(m.name, m.position):
        if nm in ('width_left_joint', 'width_right_joint'): w[nm[6]] = p
n.create_subscription(JointState, '/joint_states', js, 20)
c = {}; peak = [0.0]
def cmd(m):
    c['l'], c['r'] = m.data[0], m.data[1]
    if len(w) == 2: peak[0] = max(peak[0], abs(c['l'] - w['l']), abs(c['r'] - w['r']))
n.create_subscription(Float64MultiArray, '/width_controller/commands', cmd, 20)
pw = n.create_publisher(Float64, '/track_width_offset', 10)
pv = n.create_publisher(Twist, '/cmd_vel', 10)
reports = []
n.create_subscription(String, '/chassis/report', lambda m: reports.append(m.data), 20)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def run(target, vx, dur):
    t0 = now(); wall = time.time(); last = 0.0; reach = None; start = dict(w); peak[0] = 0.0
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
                reach_s=reach, peak_lag_mm=round(1000 * peak[0], 2), sim_s=round(now() - t0, 1))
end = time.time() + 120
while len(w) < 2 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
res = [run(0.0, 0.0, 3.0)]
for tgt in (-0.12, 0.108, 0.0): res.append(run(tgt, 0.0, 9.0))            # standing
for tgt, v in ((-0.12, 0.12), (0.108, -0.12), (0.0, 0.12)): res.append(run(tgt, v, 9.0))   # slowly driving
for r in res: print(json.dumps(r))
seen = []
for x in reports:
    if x not in seen: seen.append(x)
print('REPORTS', len(reports))
for x in seen[:6]: print('REPORT', x[:300])
json.dump(dict(runs=res, reports=seen), open(sys.argv[1], 'w'), indent=1)
