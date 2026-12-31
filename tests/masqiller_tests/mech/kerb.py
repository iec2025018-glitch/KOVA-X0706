import subprocess, re, time, json, rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
def gt():
    o = subprocess.run(['gz','model','-m','masqiller','-p'],capture_output=True,text=True,timeout=30).stdout
    n = [list(map(float,l.strip(' []').split())) for l in o.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$',l)]
    return n[-2]
rclpy.init(); n = rclpy.create_node('kerb', parameter_overrides=[Parameter('use_sim_time', value=True)]); p = n.create_publisher(Twist,'/cmd_vel',10)
now = lambda: n.get_clock().now().nanoseconds*1e-9
end = time.time()+90
while (now()==0 or p.get_subscription_count()==0) and time.time()<end: rclpy.spin_once(n, timeout_sec=0.1)
t0 = now()
while now()-t0 < 3: rclpy.spin_once(n, timeout_sec=0.05)
a = gt(); t0 = now()
while now()-t0 < 6:
    t = Twist(); t.linear.x = 0.25; p.publish(t); rclpy.spin_once(n, timeout_sec=0.02)
b = gt(); print('REPORT '+json.dumps(dict(moved_m=round(b[0]-a[0],3), z_gain_mm=round(1000*(b[2]-a[2]),1))))
