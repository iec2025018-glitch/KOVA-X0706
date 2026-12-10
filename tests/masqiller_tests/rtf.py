"""RTF only: 20 s wall at rest, 15 s wall driving forward 0.2 m/s."""
import json, os, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
rclpy.init(); n = Node('rtf', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
end = time.time() + 60
while n.count_subscribers('/cmd_vel') == 0 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def run(wall, vx):
    t = Twist(); t.linear.x = vx
    for _ in range(20): rclpy.spin_once(n, timeout_sec=0.02)
    w0, s0 = time.time(), now()
    while time.time() - w0 < wall: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
    return round((now() - s0) / (time.time() - w0), 3)
r = {'case': os.environ.get('CASE'), 'rtf_rest': run(20, 0.0), 'rtf_drive': run(15, 0.2)}
print('REPORT ' + json.dumps(r))
