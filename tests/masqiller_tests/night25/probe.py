# per-wheel request vs speed for (1) first forward move after spawn, (2) second forward move, (3) 135->180 deg heading change
import json, math, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
CN = ['front_left', 'front_right', 'rear_left', 'rear_right']
class N(Node):
    def __init__(s):
        super().__init__('probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10); s.log = []; s.req = [0] * 4; s.raw = None
        s.create_subscription(Float64MultiArray, '/wheel_controller/commands', lambda m: setattr(s, 'req', list(m.data)), 20)
        s.create_subscription(JointState, '/joint_states', s.js, 100)
    def js(s, m):
        v = dict(zip(m.name, m.velocity)); p = dict(zip(m.name, m.position))
        s.log.append((s.now(), list(s.req), [v.get(f'{c}_wheel_joint', 0) for c in CN], [math.degrees(p.get(f'{c}_steer_joint', 0)) for c in CN]))
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def run(s, sim_s, vx=0., vy=0.):
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist(); t.linear.x, t.linear.y = float(vx), float(vy); s.cmd.publish(t); rclpy.spin_once(s, timeout_sec=0.02)
def show(n, name, i0, t0):
    print(name); nxt = 0
    for t, r, w, st in n.log[i0:]:
        if t - t0 >= nxt:
            print(f'  t={t - t0:4.2f} req={[round(x, 1) for x in r]} w={[round(x, 1) for x in w]} steer={[round(x) for x in st]}'); nxt += 0.3
rclpy.init(); n = N(); end = time.time() + 90
while (n.now() == 0 or not n.log or n.cmd.get_subscription_count() == 0) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
n.run(5)
for name in ('forward_first', 'forward_second'):
    i, t = len(n.log), n.now(); n.run(3, 0.3); show(n, name, i, t); n.run(2)
c = math.cos(math.radians(135)) * 0.2
n.run(3.5, c, -c); n.run(1); i, t = len(n.log), n.now(); n.run(2.5, -0.2, 0.0); show(n, 'to_180', i, t)
print('REPORT {}')
