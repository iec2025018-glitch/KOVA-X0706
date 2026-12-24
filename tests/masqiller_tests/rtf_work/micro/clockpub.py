"""fake /clock: wall HZ messages/s, each advancing sim time by STEP (s)."""
import sys, time, rclpy
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
hz, step = float(sys.argv[1]), float(sys.argv[2])
rclpy.init(); n = rclpy.create_node('fakeclock'); p = n.create_publisher(Clock, '/clock', 10)
t = 0.0; nxt = time.perf_counter()
while True:
    t += step; m = Clock(); m.clock.sec = int(t); m.clock.nanosec = int((t % 1) * 1e9); p.publish(m)
    nxt += 1.0 / hz; d = nxt - time.perf_counter()
    if d > 0: time.sleep(d)
