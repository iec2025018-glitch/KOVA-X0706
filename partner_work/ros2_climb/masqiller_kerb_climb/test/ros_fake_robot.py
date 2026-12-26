#!/usr/bin/env python3
"""ros_fake_robot.py <sim python> <kit> <kerb mm> <seed> [steps]: the MuJoCo rover behind the topics of the masqiller stack, in place of Gazebo and ros2_control.
In: /steering_controller, /wheel_controller, /lift_controller, /width_controller /commands. Out: /joint_states, /imu/data (both 20 Hz), depth picture + camera_info (5 Hz while
somebody listens; reliable, or best effort with BEST_EFFORT=1), /robot_description, /clock, /sim_truth. /sim_fault (String): 'no_camera', 'no_joints', 'no_imu' or '' to test lost sensors."""
import json, math, os, pickle, struct, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from std_msgs.msg import Float64MultiArray, String


class Fake(Node):
    def __init__(s, a):
        super().__init__('fake_robot'); s.p = subprocess.Popen([a[0], os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sim_worker.py'), *a[1:4], (a[4:] or ['1'])[0]], stdin=subprocess.PIPE, stdout=subprocess.PIPE, env={k: v for k, v in os.environ.items() if not k.startswith(('PYTHON', 'LD_'))})
        urdf, s.K = s.read(); s.c = [[0.] * 4, [0.] * 4, [.04] * 4, 0.]; s.fault = ''; s.k = 0; q = qos_profile_sensor_data
        s.pd = s.create_publisher(String, '/robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); s.pd.publish(String(data=urdf))
        s.pj = s.create_publisher(JointState, '/joint_states', 10); s.pi = s.create_publisher(Imu, '/imu/data', q); s.pc = s.create_publisher(Image, '/camera/depth/image_raw', q if os.environ.get('BEST_EFFORT') else 5); s.pk = s.create_publisher(CameraInfo, '/camera/depth/camera_info', q); s.pt = s.create_publisher(String, '/sim_truth', 10)
        for n, i in (('steering', 0), ('wheel', 1), ('lift', 2)): s.create_subscription(Float64MultiArray, f'/{n}_controller/commands', lambda m, i=i: s.c.__setitem__(i, list(m.data)), 10)
        s.create_subscription(Float64MultiArray, '/width_controller/commands', lambda m: s.c.__setitem__(3, float(sum(m.data) / len(m.data))), 10)
        s.create_subscription(String, '/sim_fault', lambda m: setattr(s, 'fault', m.data), 10); s.pclk = s.create_publisher(Clock, '/clock', 10); s.now = 1000.; s.n = 0; s.wall = time.time(); s.gap = 0.; s.create_timer(.01, s.clock); s.get_logger().info('fake robot ready')
    def read(s): return pickle.loads(s.p.stdout.read(struct.unpack('<I', s.p.stdout.read(4))[0]))
    def clock(s):
        """/clock in 10 ms steps, one simulator step every 50 ms: if this computer is too slow, ROS time slows down too, as with Gazebo"""
        s.gap = max(s.gap, time.time() - s.wall); s.wall = time.time(); s.now += .01; s.n += 1; m = Clock(); m.clock.sec = int(s.now); m.clock.nanosec = int((s.now % 1) * 1e9); s.pclk.publish(m); s.stamp = m.clock
        if s.n % 5 == 0: s.step()
    def step(s):
        pic = s.k % 4 == 0 and s.pc.get_subscription_count() > 0; b = pickle.dumps((s.c, pic), 4); s.p.stdin.write(struct.pack('<I', len(b)) + b); s.p.stdin.flush(); r = s.read(); s.k += 1; now = s.stamp
        if s.fault != 'no_joints': m = JointState(name=r['joints'][0], position=[float(x) for x in r['joints'][1]], velocity=[float(x) for x in r['joints'][2]]); m.header.stamp = now; s.pj.publish(m)
        if s.fault != 'no_imu': m = Imu(); m.header.stamp = now; o = m.orientation; o.x, o.y, o.z, o.w = map(float, r['imu'][0]); m.angular_velocity.z = r['imu'][1]; s.pi.publish(m)
        if pic and s.fault != 'no_camera':
            f, _, cx, cy = s.K; k = CameraInfo(width=640, height=480, k=[f, 0., cx, 0., f, cy, 0., 0., 1.]); m = Image(width=640, height=480, encoding='32FC1', step=2560); m.data = r['depth']
            for x in (k, m): x.header.stamp = now; x.header.frame_id = 'camera_optical_frame'
            s.pk.publish(k); s.pc.publish(m)
        if s.k % 10 == 0: s.pt.publish(String(data=json.dumps({k: r[k] for k in ('t', 'on_top', 'tilt', 'x')} | dict(cmd=s.c, longest_wall_gap=round(s.gap, 2)))))


rclpy.init(); n = Fake(sys.argv[1:])
try: rclpy.spin(n)
except BaseException as e: print(type(e).__name__, e)
finally: n.p.kill()
