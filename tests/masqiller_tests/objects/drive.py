import json, math, os, sys, time
import cv2, numpy as np, rclpy, subprocess
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import String
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('obj_drive'); n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
OUT = os.path.expanduser('~/swerve_metrics/masqiller_tests/objects')
st = dict(x=None, obj=None, img=None, ov=None, out=None)
seen = {}
def on_obj(m):
    d = json.loads(m.data); st['obj'] = d
    for o in d['objects']:
        s = seen.setdefault(o['name'], [0, 0.0]); s[0] += 1; s[1] = max(s[1], o['score'])
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('x', m.pose.pose.position.x), 10)
n.create_subscription(String, '/perception/objects', on_obj, 10)
n.create_subscription(Image, '/perception/objects/image', lambda m: st.__setitem__('ov', m), 1)
n.create_subscription(Twist, '/cmd_vel_objects', lambda m: st.__setitem__('out', m), 10)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
def spin(sec, vx=None):
    t0 = n.get_clock().now().nanoseconds; w = time.time()
    while (n.get_clock().now().nanoseconds - t0) < sec * 1e9 and time.time() - w < sec * 8 + 30:
        if vx is not None:
            c = Twist(); c.linear.x = vx; pub.publish(c)
        rclpy.spin_once(n, timeout_sec=0.05)
def save(name):
    m = st['ov']
    if m: cv2.imwrite(f'{OUT}/{name}.jpg', np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3))
t = time.time()
while (st['obj'] is None or st['x'] is None) and time.time() - t < 240: rclpy.spin_once(n, timeout_sec=0.2)
if st['obj'] is None: print('RESULT no detector output'); sys.exit(1)
spin(4); save('start'); print('at start:', st['obj'])
spin(25, 0.3); save('stopped')
x1 = st['x']; print(f'forward 25 s at 0.3 m/s: odom x {x1:.2f} m, person at 4.5 m, gap base->person {4.5 - x1:.2f} m')
print('status:', st['obj']['speed_limit'], st['obj']['reason'], 'out vx', st['out'].linear.x if st['out'] else None)
spin(4, -0.2); print(f'reverse 4 s: odom x {st["x"]:.2f} (was {x1:.2f})')
subprocess.run(['gz', 'service', '-s', '/world/masqiller_test/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000', '--req', 'name: "person", position: {x: 4.5, y: 6.0, z: 0}'], capture_output=True)
x2 = st['x']; spin(8, 0.3); save('after_move')
print(f'person moved away, forward 8 s: odom x {st["x"]:.2f} (was {x2:.2f}), limit {st["obj"]["speed_limit"]} {st["obj"]["reason"]}')
# chair in path, 1.6 m ahead of the rover
x3 = st['x']
subprocess.run(['gz', 'service', '-s', '/world/masqiller_test/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000', '--req', 'name: "chair", position: {x: %.2f, y: 0, z: 0}' % (x3 + 1.6)], capture_output=True)
spin(3); save('chair_ahead'); spin(12, 0.2); save('chair_stop')
print(f'chair in path: odom x {x3:.2f} -> {st["x"]:.2f}, chair centre at {x3 + 1.6:.2f}, gap {x3 + 1.6 - st["x"]:.2f} m, limit {st["obj"]["speed_limit"]} {st["obj"]["reason"]}')
print('objects at end:', st['obj']['objects'])
x4 = st['x']; spin(4, -0.2); spin(4)
print(f'after backing off {x4 - st["x"]:.2f} m: limit {st["obj"]["speed_limit"]} {st["obj"]["reason"]}')
print('all detections {name: [frames, best score]}:', seen)
