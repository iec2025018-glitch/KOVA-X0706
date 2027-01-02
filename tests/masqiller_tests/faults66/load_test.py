# lift 40 mm with the stepper model on; report the load it sees per leg (weight above the lifts / 4 = about 17 N)
import json, os, time, rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String, Float64MultiArray
rclpy.init(); n = rclpy.create_node('load_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = []; n.create_subscription(String, '/stepper_model/state', lambda m: st.append(json.loads(m.data)), 10)
p = n.create_publisher(Float64MultiArray, os.environ.get('LIFT_TOPIC', '/lift_controller/commands'), 10)
info = lambda: [t for t, _ in n.get_topic_names_and_types() if 'lift' in t or 'stepper' in t]
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def spin(dt):
    t0 = now(); w = time.time()
    while now() - t0 < dt and time.time() - w < 30 * dt + 60: rclpy.spin_once(n, timeout_sec=0.05)
spin(5); print('BEFORE', st[-1]['lift']['load'] if st else None)
for k in range(40):
    p.publish(Float64MultiArray(data=[0.04] * 4)); spin(0.5)
    if k in (6, 39): print('T', k, 'load', st[-1]['lift']['load'], 'pos', st[-1]['lift']['true'], 'lost', st[-1]['lift']['lost_full_steps'], flush=True)
