import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
dur = float(sys.argv[1]); qos = qos_profile_sensor_data
if len(sys.argv) > 2 and sys.argv[2] == 'reliable': qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
dtopic = sys.argv[3] if len(sys.argv) > 3 else '/camera/depth/image_raw'
rclpy.init(); nd = Node('tx_sub'); c, d = set(), set()
nd.create_subscription(Image, '/camera/image_raw', lambda m: c.add(m.header.stamp.sec), qos)
nd.create_subscription(Image, dtopic, lambda m: d.add(m.header.stamp.sec), qos)
t0 = time.time()
while time.time() - t0 < dur: rclpy.spin_once(nd, timeout_sec=0.1)
print(f'colour {len(c)} depth {len(d)} pairs {len(c & d)}')
