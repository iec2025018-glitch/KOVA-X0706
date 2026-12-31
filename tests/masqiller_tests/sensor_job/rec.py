# records every sensor topic in the test room: static, spin, drive, then parked on the 10 deg ramp
import pickle, subprocess, sys, time, math, os, numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, LaserScan, Imu, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

OUT = sys.argv[1]
TOF = [f'/tof/{c}_{k}' for c in ('fl', 'fr', 'bl', 'br') for k in ('obstacle', 'cliff')]
PF = OUT + '.poses'
pose = subprocess.Popen(['gz', 'topic', '-e', '--json-output', '-t', '/world/masqiller_test/dynamic_pose/info'], stdout=open(PF, 'w'))

def truth_from_file(spans):
    import json
    out = []
    for line in open(PF):
        try: j = json.loads(line)
        except ValueError: continue
        st = j.get('header', {}).get('stamp', {}); t = int(st.get('sec', 0)) + 1e-9 * st.get('nsec', 0)
        for p in j.get('pose', []):
            if p.get('name') == 'masqiller':
                x, q = p.get('position', {}), p.get('orientation', {})
                ph = next((n for n, a, b in spans if a <= t <= b), 'wait')
                out.append((t, x.get('x', 0), x.get('y', 0), x.get('z', 0), q.get('x', 0), q.get('y', 0), q.get('z', 0), q.get('w', 0), ph))
    return out

def ser(m):
    t = type(m).__name__
    h = getattr(m, 'header', None)
    st = h.stamp.sec + 1e-9 * h.stamp.nanosec if h else 0.0
    fr = h.frame_id if h else ''
    if t == 'Image': return dict(t=st, f=fr, h=m.height, w=m.width, enc=m.encoding, step=m.step, data=bytes(m.data))
    if t == 'CameraInfo': return dict(t=st, f=fr, h=m.height, w=m.width, k=list(m.k))
    if t == 'PointCloud2': return dict(t=st, f=fr, h=m.height, w=m.width, step=m.point_step, row=m.row_step,
                                       fields={x.name: (x.offset, x.datatype) for x in m.fields}, data=bytes(m.data))
    if t == 'LaserScan': return dict(t=st, f=fr, r=list(m.ranges), amin=m.angle_min, amax=m.angle_max, rmin=m.range_min, rmax=m.range_max)
    if t == 'Imu':
        g, a, o = m.angular_velocity, m.linear_acceleration, m.orientation
        return dict(t=st, f=fr, g=(g.x, g.y, g.z), a=(a.x, a.y, a.z), q=(o.x, o.y, o.z, o.w), gcov=list(m.angular_velocity_covariance))
    if t == 'JointState': return dict(t=st, name=list(m.name), pos=list(m.position), vel=list(m.velocity))
    if t == 'Odometry':
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        return dict(t=st, p=(p.x, p.y, p.z), q=(q.x, q.y, q.z, q.w), v=(v.linear.x, v.linear.y, v.angular.z))

class R(Node):
    def __init__(s):
        super().__init__('sensor_record', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.d = {}; s.phase = 'wait'; s.spans = []
        s.buf = Buffer(); TransformListener(s.buf, s)
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        for topic, typ in [('/lidar/points', PointCloud2), ('/camera/image_raw', Image), ('/camera/camera_info', CameraInfo),
                ('/camera/depth/image_raw', Image), ('/camera/depth/camera_info', CameraInfo), ('/camera/points', PointCloud2),
                ('/camera_rear/image_raw', Image), ('/camera_rear/camera_info', CameraInfo), ('/imu/data', Imu), ('/imu/data_raw', Imu), ('/imu/a/data', Imu),
                ('/imu/b/data', Imu), ('/imu/c/data', Imu), ('/joint_states', JointState), ('/odom', Odometry),
                ('/camera/depth/image_noisy', Image), ('/imu/data/delayed', Imu), ('/camera/depth/image_raw/delayed', Image),
                ('/lidar/points/delayed', PointCloud2)] + [(t, Imu) for t in ('/imu/a/data/vib', '/imu/b/data/vib', '/imu/a/data/vib/filtered_vib')] + [('/camera/image_raw/vib', Image), ('/lidar/points/vib', PointCloud2), ('/tof/fl_cliff/vib', LaserScan)] + [(t, LaserScan) for t in TOF]:
            s.create_subscription(typ, topic, lambda m, n=topic: s.got(n, m), Q)
        s.stamps = {}; s.count = {}
    def now(s): return s.get_clock().now().nanoseconds * 1e-9
    def got(s, n, m):
        if s.phase == 'wait': return
        h = m.header.stamp; s.stamps.setdefault((s.phase, n), []).append(h.sec + 1e-9 * h.nanosec)
        cap = {'/lidar/points': 30, '/camera/depth/image_raw': 8, '/camera/depth/image_noisy': 8, '/camera/image_raw': 2,
               '/camera_rear/image_raw': 2, '/camera/points': 1, '/camera/depth/image_raw/delayed': 2, '/camera/image_raw/vib': 2, '/lidar/points/vib': 2, '/lidar/points/delayed': 2}
        heavy = n in cap
        if heavy and s.phase == 'vibdrive' and s.now() - s.spans[-1][1] < 1.2: return   # wheels must be turning
        if heavy and s.phase not in ('static', 'ramp', 'drop', 'vibdrive'): return
        L = s.d.setdefault((s.phase, n), [])
        if len(L) < cap.get(n, 100000): L.append(ser(m))
    def run_for(s, sec, vx=0.0, wz=0.0):
        t0 = s.now(); w0 = time.time(); s.spans.append((s.phase, t0, t0 + sec))
        while s.now() - t0 < sec and time.time() - w0 < 120:
            tw = Twist(); tw.linear.x = vx; tw.angular.z = wz; s.cmd.publish(tw)
            rclpy.spin_once(s, timeout_sec=0.02)

rclpy.init(); n = R()
try:
    n.run_for(8)                       # settle
    n.phase = 'static'; n.run_for(6)
    tfs = {}
    frames = ['lidar_link', 'camera_link', 'camera_optical_frame', 'camera_rear_link', 'camera_rear_optical_frame', 'imu_link',
              'imu_a_link', 'imu_b_link', 'imu_c_link', 'base_link'] + [f'tof_{t[5:]}_link' for t in TOF]
    for f in frames:
        try:
            tr = n.buf.lookup_transform('base_footprint', f, rclpy.time.Time()).transform
            tfs[f] = ((tr.translation.x, tr.translation.y, tr.translation.z), (tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
        except Exception as e: tfs[f] = str(e)
    n.phase = 'spin'; n.run_for(6, wz=0.6)
    n.phase = 'stop1'; n.run_for(3)
    n.phase = 'drive'; n.run_for(2.0, vx=0.3)
    n.phase = 'brake'; n.run_for(3)
    def put(x, y, z):
        subprocess.run(['gz', 'service', '-s', '/world/masqiller_test/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '8000', '--req', 'name: "masqiller", position: {x: %f, y: %f, z: %f}, orientation: {w: 1}' % (x, y, z)])
    vib = subprocess.Popen(['ros2', 'launch', os.path.expanduser('~/ros2_ws/src/swerve_sim_env/launch/vibration.launch.py'), 'filter:=true'],
                           stdout=open(OUT + '.vib.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.phase = 'wait'; put(0, 0, 0.02); n.run_for(5)
    n.phase = 'vibstill'; n.run_for(3)
    n.phase = 'vibdrive'; n.run_for(2.5, vx=0.3)
    n.phase = 'wait'; n.run_for(2); put(-1.0, 0.9, 0.27); n.run_for(5)
    n.phase = 'drop'; n.run_for(5)
    os.killpg(vib.pid, 2); vib.wait(20)
    n.phase = 'wait'; put(0, 0, 0.02); n.run_for(3)
    n.phase = 'wait'
    req = ('name: "masqiller", position: {x: 1.6, y: -2.3, z: 0.32}, orientation: {x: 0, y: %f, z: 0, w: %f}'
           % (math.sin(-math.radians(10) / 2), math.cos(math.radians(10) / 2)))
    r = subprocess.run(['gz', 'service', '-s', '/world/masqiller_test/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                        'gz.msgs.Boolean', '--timeout', '8000', '--req', req], capture_output=True, text=True)
    print('set_pose', r.stdout.strip(), r.stderr.strip())
    n.run_for(6); n.phase = 'ramp'; n.run_for(5)
finally:
    pose.kill(); pose.wait(); truth = truth_from_file(n.spans); print('truth samples', len(truth))
    pickle.dump(dict(d=n.d, truth=truth, stamps=n.stamps, tf=locals().get('tfs', {})), open(OUT, 'wb'))
    print('saved', OUT, {f'{k[0]}:{k[1]}': len(v) for k, v in n.d.items() if k[0] == 'static'})
