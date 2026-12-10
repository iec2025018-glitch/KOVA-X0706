"""Leveller check at rest: spring compression, IMU roll/pitch and lift positions over 30 s sim, then a short drive."""
import json, math, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu
L = ['front_left', 'front_right', 'rear_left', 'rear_right']
rclpy.init(); n = Node('lev_rest', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {'js': None, 'rp': (0, 0)}
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', dict(zip(m.name, m.position))), 20)
def imu(m):
    q = m.orientation
    st['rp'] = (math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))),
                math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))))
n.create_subscription(Imu, '/imu/data', imu, 20)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or st['js'] is None) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def snap():
    j = st['js']
    return dict(susp_mm=[round(1e3 * j[f'{l}_suspension_joint'], 1) for l in L], lift_mm=[round(1e3 * j[f'{l}_lift_joint'], 1) for l in L],
                roll=round(st['rp'][0], 2), pitch=round(st['rp'][1], 2))
def hold(s, vx=0.0):
    t = Twist(); t.linear.x = vx; t0 = now()
    while now() - t0 < s: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
rep = {}
hold(1.0); rep['t1'] = snap(); hold(10.0); rep['t11'] = snap(); hold(20.0); rep['t31'] = snap()
hold(4.0, 0.3); rep['after_drive'] = snap(); hold(10.0); rep['after_stop_10s'] = snap()
print('REPORT ' + json.dumps(rep))
