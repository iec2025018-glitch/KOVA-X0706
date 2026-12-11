import sys, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
rate, n = float(sys.argv[1]), int(sys.argv[2])
rclpy.init(); nd = Node('vo_bench_pub'); q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
pc = nd.create_publisher(Image, '/camera/image_raw', q); pd = nd.create_publisher(Image, '/camera/depth/image_raw', q)
ic = nd.create_publisher(CameraInfo, '/camera/camera_info', q); idp = nd.create_publisher(CameraInfo, '/camera/depth/camera_info', q)
rgb = np.random.randint(0, 255, (480, 640, 3), np.uint8).tobytes(); dep = np.full((480, 640), 1.0, np.float32).tobytes()
time.sleep(3.0)
for k in range(n):
    s = 100 + k / rate; sec, ns = int(s), int(round((s % 1) * 1e9))
    for pub, img in ((pc, Image(height=480, width=640, encoding='rgb8', step=1920, data=rgb)), (pd, Image(height=480, width=640, encoding='32FC1', step=2560, data=dep))):
        img.header.stamp.sec, img.header.stamp.nanosec = sec, ns; img.header.frame_id = 'camera_optical_frame'; pub.publish(img)
    for pub, f in ((ic, 465.6), (idp, 337.2)):
        ci = CameraInfo(width=640, height=480); ci.k = [f, 0.0, 320.0, 0.0, f, 240.0, 0.0, 0.0, 1.0]; ci.header.frame_id = 'camera_optical_frame'; pub.publish(ci)
    time.sleep(1.0 / rate)
