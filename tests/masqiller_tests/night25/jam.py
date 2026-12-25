# paired test of fault_detector others_ratio 0.6 (ours) vs 0.3 (partner claim): drive up slope, jam a wheel
import json, math, os, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Float64MultiArray
FD = os.path.expanduser('~/ros2_ws/install/masqiller_description/lib/masqiller_description/fault_detector.py')
CN = ['front_left', 'front_right', 'rear_left', 'rear_right']; JAM = os.environ.get('JAM', 'front_left')
procs = []
for tag, r in (('r06', 0.6), ('r03', 0.3)):
    procs.append(subprocess.Popen(['python3', FD, '--ros-args', '-r', f'__node:=fd_{tag}', '-p', 'use_sim_time:=true', '-p', f'others_ratio:={r}',
        '-r', f'/fault_detector/events:=/{tag}/events', '-r', f'/fault/failed_wheels:=/{tag}/failed'], stdout=open(f'fd_{tag}_{os.environ["TAG"]}.log', 'w'), stderr=subprocess.STDOUT))
class N(Node):
    def __init__(s):
        super().__init__('jam_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10); s.f = s.create_publisher(String, '/fault_injector/command', 10)
        s.ev = {'r06': [], 'r03': []}; s.req = None; s.w = None; s.ratios = []; s.jr = []
        for t in s.ev: s.create_subscription(String, f'/{t}/events', lambda m, t=t: s.ev[t].append((s.now(), m.data)), 20)
        s.create_subscription(Float64MultiArray, '/wheel_controller/commands', lambda m: setattr(s, 'req', list(m.data)), 20)
        s.create_subscription(JointState, '/joint_states', s.js, 50)
    def js(s, m):
        d = dict(zip(m.name, m.velocity))
        if s.req and f'{CN[0]}_wheel_joint' in d:
            o = [d[f'{c}_wheel_joint'] / s.req[i] for i, c in enumerate(CN) if c != JAM and abs(s.req[i]) > 2]
            if o: s.ratios.append((s.now(), sorted(o)[len(o) // 2])); j = CN.index(JAM); s.jr.append((s.now(), d[f"{JAM}_wheel_joint"] / s.req[j] if abs(s.req[j]) > 2 else None))
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def run(s, sim_s, v):
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist(); t.linear.x = v; s.cmd.publish(t); rclpy.spin_once(s, timeout_sec=0.02)
rclpy.init(); n = N(); end = time.time() + 90
while (n.now() == 0 or n.f.get_subscription_count() == 0) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
n.run(3, 0.0); start = n.now(); n.run(5, 0.3); tj = n.now(); n.f.publish(String(data=f'{JAM}:locked')); n.run(5, 0.3); n.run(1, 0.0)
rep = {'slope': os.environ['SLOPE'], 'jam': JAM}
jr = [r for t, r in n.jr if t > tj + 0.5 and t < tj + 4.5 and r is not None]; rep["jammed_wheel_speed_ratio"] = round(sorted(jr)[len(jr) // 2], 2) if jr else None
med = [r for t, r in n.ratios if t > tj + 0.5 and t < tj + 4.5]
rep['other_wheels_median_speed_ratio_after_jam'] = round(sorted(med)[len(med) // 2], 2) if med else None
for t, ev in n.ev.items():
    pre = [e for ts, e in ev if ts < tj]; post = [(ts, e) for ts, e in ev if ts >= tj]
    hit = [ts - tj for ts, e in post if JAM in e]
    rep[t] = dict(false_alarms_before_jam=len(pre), detected=bool(hit), delay_s=round(hit[0], 2) if hit else None, first_event=post[0][1][:90] if post else None)
print('REPORT ' + json.dumps(rep))
for p in procs: p.send_signal(2)
