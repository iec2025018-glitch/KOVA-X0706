"""Ride-height test: command all lifts 0 -> 0.06 -> 0 and log lift joints, springs and body height."""
import json, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
L = ['front_left', 'front_right', 'rear_left', 'rear_right']
def z():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return round(nums[-2][2], 4)
rclpy.init(); n = Node('lift_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {}
n.create_subscription(JointState, '/joint_states', lambda m: st.update(dict(zip(m.name, zip(m.position, m.velocity)))), 20)
pub = n.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
end = time.time() + 60
while (n.count_subscribers('/lift_controller/commands') == 0 or not st) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
rep = {'samples': []}
def snap(tag):
    rep['samples'].append(dict(tag=tag, t=round(now(), 2), body_z=z(),
        lift_mm=[round(1e3 * st[f'{l}_lift_joint'][0], 1) for l in L],
        lift_vel=[round(1e3 * st[f'{l}_lift_joint'][1], 1) for l in L],
        susp_mm=[round(1e3 * st[f'{l}_suspension_joint'][0], 1) for l in L]))
def hold(target, s, tag):
    t0 = now(); k = 0
    while now() - t0 < s:
        pub.publish(Float64MultiArray(data=[target] * 4)); rclpy.spin_once(n, timeout_sec=0.02); k += 1
        if k % 60 == 0: snap(tag)
t0w = time.time()
while now() < 1.0 and time.time() - t0w < 30: rclpy.spin_once(n, timeout_sec=0.05)
import os
snap('start')
for i, tv in enumerate(map(float, os.environ.get('TARGETS', '0.06,0.0').split(','))):
    hold(tv, float(os.environ.get('HOLD', '8')), f'c{i}_{tv}'); snap(f'end{i}_{tv}')
print('REPORT ' + json.dumps(rep))
