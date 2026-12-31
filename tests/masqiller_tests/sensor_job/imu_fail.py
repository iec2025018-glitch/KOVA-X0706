# publishes three level IMUs, kills unit A half way, counts fused output in both halves
import subprocess, sys, time, os, rclpy
from sensor_msgs.msg import Imu
node = subprocess.Popen(['python3', sys.argv[1], '--ros-args', '-p', 'use_tf:=false'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
rclpy.init(); n = rclpy.create_node('imu_fail_test')
pubs = [n.create_publisher(Imu, f'/imu/{u}/data', 50) for u in 'abc']
got = []; n.create_subscription(Imu, '/imu/data_fused', lambda m: got.append(1), 200)
accs = [(0, 0, 9.81), (0, 0, 9.81), (-9.81, 0, 0)]   # level robot seen by each mounting
def run(sec, alive):
    t0 = time.time(); k = 0
    while time.time() - t0 < sec:
        st = n.get_clock().now().to_msg()
        for i in alive:
            m = Imu(); m.header.stamp = st; m.header.frame_id = 'imu_link'
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, accs[i])
            pubs[i].publish(m)
        rclpy.spin_once(n, timeout_sec=0.005); k += 1
try:
    run(3, (0, 1, 2)); got.clear(); run(3, (0, 1, 2)); a = len(got); got.clear(); run(3, (1, 2)); b = len(got); got.clear(); run(3, (0, 1, 2)); c = len(got)
    print(f'fused messages per 3 s: all three {a}, IMU A dead {b}, A back {c}')
finally:
    node.kill(); node.wait()
