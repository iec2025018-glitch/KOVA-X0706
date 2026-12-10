import re, subprocess, time, os
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
def gz(*a):
    return subprocess.run(['gz', 'model', '-m', 'masqiller', *a], capture_output=True, text=True, timeout=30).stdout
def lpose(link):
    nums = [l.strip() for l in gz('-l', link).splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return nums[:2]
rclpy.init(); n = Node('lift_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {}
n.create_subscription(JointState, '/joint_states', lambda m: st.update(dict(zip(m.name, zip(m.position, m.velocity, m.effort or [0.0]*len(m.name))))), 20)
ps = n.create_publisher(Float64MultiArray, '/steering_controller/commands', 10)
pl = n.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
t0 = time.time()
while (not st or n.get_clock().now().nanoseconds < 2e9) and time.time() - t0 < 60: rclpy.spin_once(n, timeout_sec=0.1)
show = lambda tag: print(tag, {k: tuple(round(x, 4) for x in v) for k, v in sorted(st.items()) if 'lift' in k or 'front_left_steer' in k}, flush=True)
print('JOINT NAMES', sorted(st)); show('start')
print('FL carriage pose', lpose('front_left_lift_carriage'), 'left_arm', lpose('left_arm'), 'base_link', lpose('base_link'))
print(gz('-j', 'front_left_lift_joint')[-1500:])
def drive(pub, val, s):
    t = time.time()
    while time.time() - t < s: pub.publish(Float64MultiArray(data=[val]*4)); rclpy.spin_once(n, timeout_sec=0.02)
drive(ps, 0.5, 3); show('after steer 0.5')
drive(pl, 0.06, 6); show('after lift 0.06')
print('FL carriage pose', lpose('front_left_lift_carriage'), 'left_arm', lpose('left_arm'), 'base_link', lpose('base_link'))
print('REPORT {}')
