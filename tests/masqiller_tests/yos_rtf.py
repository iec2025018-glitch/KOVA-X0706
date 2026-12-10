"""RTF + server memory: settle, 20 s wall at rest, 20 s wall driving 0.2 m/s forward. Needs WPID (harness_yos.sh)."""
import json, os, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
def mem_mb():
    pg = int(os.environ['WPID']); rss = hwm = 0
    for d in os.listdir('/proc'):
        if not d.isdigit(): continue
        try:
            st = open(f'/proc/{d}/stat').read().rsplit(')', 1)[1].split()
            if int(st[2]) != pg: continue
            for l in open(f'/proc/{d}/status'):
                if l.startswith('VmRSS'): rss += int(l.split()[1])
                if l.startswith('VmHWM'): hwm += int(l.split()[1])
        except Exception: pass
    return round(rss / 1024), round(hwm / 1024)
rclpy.init(); n = Node('yos_rtf', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 60
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
def run(wall, vx):
    t = Twist(); t.linear.x = vx; w0, s0 = time.time(), now()
    while time.time() - w0 < wall: pub.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
    return round((now() - s0) / (time.time() - w0), 3)
run(5, 0.0)
r = {'case': os.environ.get('CASE'), 'rtf_rest': run(20, 0.0), 'rtf_drive': run(20, 0.2)}
run(3, 0.0); r['mem_rss_hwm_mb'] = mem_mb(); r['load'] = open('/proc/loadavg').read().split()[0]
print('REPORT ' + json.dumps(r))
