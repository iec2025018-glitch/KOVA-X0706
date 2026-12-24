import rclpy, time
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
rclpy.init(); n = rclpy.create_node('cc'); ts = []
n.create_subscription(Clock, '/clock', lambda m: ts.append(m.clock.sec + m.clock.nanosec * 1e-9), QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
end = time.time() + 6
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
d = sorted(set(round(b - a, 4) for a, b in zip(ts, ts[1:])))
print('ros /clock msgs', len(ts), 'sim span', round(ts[-1] - ts[0], 3) if ts else None, 'distinct intervals', d[:6])
