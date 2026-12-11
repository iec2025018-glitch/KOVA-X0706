import sys, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
rate = float(sys.argv[1]); n = int(sys.argv[2])
rclpy.init(); nd = Node('tx_pub')
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)  # like ros_gz_bridge
pc = nd.create_publisher(Image, '/camera/image_raw', q); pd = nd.create_publisher(Image, '/camera/depth/image_raw', q)
rgb = np.random.randint(0, 255, (480, 640, 3), np.uint8).tobytes(); dep = np.random.rand(480, 640).astype(np.float32).tobytes()
time.sleep(3.0)
for k in range(n):
    s = k + 1
    c = Image(height=480, width=640, encoding='rgb8', step=1920, data=rgb); c.header.stamp.sec = s
    d = Image(height=480, width=640, encoding='32FC1', step=2560, data=dep); d.header.stamp.sec = s
    pc.publish(c); pd.publish(d)
    time.sleep(1.0 / rate)
time.sleep(2.0); print('pub done', n)
