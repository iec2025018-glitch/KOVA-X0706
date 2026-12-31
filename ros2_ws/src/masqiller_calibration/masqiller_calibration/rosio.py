"""ROS side shared by the calibration CLIs: a recorder node, robot motion helpers and session storage.

Every tool records raw data into a session directory (one .npz + .json per step), then solves offline from that
directory, so a run can be re-solved, compared or shared without the robot.
"""
import json
import math
import os
import sys
import time

import numpy as np

STEER = [n + '_steer_joint' for n in ('front_left', 'front_right', 'rear_left', 'rear_right')]
WHEEL = [n + '_wheel_joint' for n in ('front_left', 'front_right', 'rear_left', 'rear_right')]
LIFT = [n + '_lift_joint' for n in ('front_left', 'front_right', 'rear_left', 'rear_right')]
WIDTH = ['width_left_joint', 'width_right_joint']
JS_NAMES = STEER + WHEEL + LIFT + WIDTH


# ------------------------------------------------------------------------------------------------ storage
class Session:
    def __init__(self, path):
        self.path = os.path.abspath(os.path.expanduser(path)); os.makedirs(self.path, exist_ok=True)

    def save(self, name, arrays, meta=None):
        np.savez_compressed(os.path.join(self.path, name + '.npz'), **{k: np.asarray(v) for k, v in arrays.items()})
        with open(os.path.join(self.path, name + '.json'), 'w') as f:
            json.dump(meta or {}, f, indent=1, default=float)

    def load(self, name):
        d = dict(np.load(os.path.join(self.path, name + '.npz'), allow_pickle=False))
        mp = os.path.join(self.path, name + '.json')
        meta = json.load(open(mp)) if os.path.exists(mp) else {}
        return d, meta

    def names(self, prefix=''):
        return sorted(f[:-4] for f in os.listdir(self.path) if f.endswith('.npz') and f.startswith(prefix))

    def exists(self, name):
        return os.path.exists(os.path.join(self.path, name + '.npz'))


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


# ------------------------------------------------------------------------------------------------ converters
def conv_imu(m):
    return [stamp(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]


def conv_scan(m):
    return (stamp(m), m.angle_min, m.angle_increment, m.range_min, m.range_max, np.asarray(m.ranges, np.float32))


def conv_js(m):
    idx = {n: i for i, n in enumerate(m.name)}
    p = [m.position[idx[n]] if n in idx else np.nan for n in JS_NAMES]
    v = [m.velocity[idx[n]] if (n in idx and len(m.velocity) > idx[n]) else np.nan for n in JS_NAMES]
    return [stamp(m)] + p + v


def conv_pose(m):
    p, q = m.pose.position, m.pose.orientation
    return [stamp(m), p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def image_to_np(m):
    enc = m.encoding.lower()
    if enc in ('rgb8', 'bgr8'):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return a[:, :, ::-1].copy() if enc == 'rgb8' else a.copy()        # -> BGR
    if enc in ('mono8', '8uc1'):
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width].copy()
    if enc in ('32fc1',):
        return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].copy()
    if enc in ('16uc1', 'mono16'):
        return np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].astype(np.float32) / 1000.0
    raise ValueError(f'unsupported image encoding {m.encoding}')


def scans_to_arrays(scans):
    """list of conv_scan tuples -> dict of arrays (all scans must have the same geometry)."""
    if not scans:
        return dict(scan_t=np.zeros(0), scan_r=np.zeros((0, 0), np.float32), scan_meta=np.zeros(4))
    t = np.array([s[0] for s in scans]); R = np.stack([s[5] for s in scans])
    return dict(scan_t=t, scan_r=R, scan_meta=np.array(scans[0][1:5], float))


# ------------------------------------------------------------------------------------------------ ROS node
class CalibNode:
    """Thin wrapper around an rclpy node: subscriptions that append to lists while `recording` is on, motion helpers."""

    def __init__(self, name='masq_calib', sim_time=None, imu_topics=None, scan_topic='/scan', js_topic='/joint_states',
                 truth_topic=None, extra=None):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import PoseStamped, Twist
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from std_msgs.msg import Float64, Float64MultiArray
        self.rclpy = rclpy; self.Twist = Twist; self.F64 = Float64; self.F64A = Float64MultiArray
        if not rclpy.ok():
            rclpy.init()
        if sim_time is None:
            sim_time = os.environ.get('CALIB_SIM_TIME', '0') == '1'
        self.node = Node(name, parameter_overrides=[Parameter('use_sim_time', value=bool(sim_time))])
        self.buf = {}; self.recording = False; self.latest = {}
        self.imu_topics = imu_topics or {'a': '/imu/a/data', 'b': '/imu/b/data', 'c': '/imu/c/data'}
        qos = qos_profile_sensor_data
        for k, t in self.imu_topics.items():
            self._sub(Imu, t, 'imu_' + k, conv_imu, qos)
        if scan_topic:
            self._sub(LaserScan, scan_topic, 'scan', conv_scan, qos)
        if js_topic:
            self._sub(JointState, js_topic, 'js', conv_js, 50)
        if truth_topic:
            self._sub(PoseStamped, truth_topic, 'truth', conv_pose, 20)
        for key, (typ, topic, conv) in (extra or {}).items():
            self._sub(typ, topic, key, conv, qos)
        self.pub_cmd = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_lift = self.node.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)

    def _sub(self, typ, topic, key, conv, qos):
        self.buf[key] = []

        def cb(m, key=key, conv=conv):
            self.latest[key] = m
            if self.recording:
                self.buf[key].append(conv(m))
        self.node.create_subscription(typ, topic, cb, qos)

    # ---- time
    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def catch_up(self, wall=0.1):
        """process everything queued while the node was not spun (e.g. during a subprocess).  With sim time the node
        clock only advances when the /clock callback runs (depth-1 subscription), so after a pause now() is stale
        until then; without this, spin_for() took t0 from the stale clock and ended after the first callback."""
        w0 = time.time()
        while self.rclpy.ok() and time.time() - w0 < wall:
            self.rclpy.spin_once(self.node, timeout_sec=0.01)

    def spin_for(self, dur, step=None, catch_up=True):
        """spin `dur` seconds of ROS time (sim time aware); step() is called ~50 Hz."""
        if catch_up:
            self.catch_up()
        t0 = self.now(); w0 = time.time()
        while self.rclpy.ok():
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
            if step is not None:
                step()
            t = self.now()
            if t0 > 0 and t - t0 >= dur:
                break
            if t0 <= 0:                      # clock not running yet
                t0 = t
            if time.time() - w0 > 60 + 20 * dur:
                self.node.get_logger().warning('spin_for: wall-clock timeout (is /clock running?)')
                break

    def wait_for(self, keys, timeout=60.0):
        w0 = time.time()
        while time.time() - w0 < timeout:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if all(k in self.latest for k in keys):
                return True
        missing = [k for k in keys if k not in self.latest]
        self.node.get_logger().warning(f'no data on {missing} after {timeout:.0f} s')
        return False

    # ---- recording
    def record(self, dur, keys=None, step=None):
        keys = keys or list(self.buf)
        self.catch_up()                      # bring the clock up to date and drop stale queued samples first
        for k in self.buf:
            self.buf[k] = []
        self.recording = True
        self.spin_for(dur, step, catch_up=False)
        self.recording = False
        return {k: list(self.buf[k]) for k in keys}

    # ---- motion
    def cmd(self, vx=0.0, vy=0.0, wz=0.0):
        m = self.Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub_cmd.publish(m)

    def drive(self, vx, vy, wz, dur, settle=1.0):
        """constant body twist for dur s (cmd_vel at 20 Hz), then zero and settle."""
        last = [0.0]

        def step():
            t = self.now()
            if t - last[0] >= 0.05:
                self.cmd(vx, vy, wz); last[0] = t
        self.spin_for(dur, step)
        self.stop(settle)

    def stop(self, settle=1.0):
        last = [0.0]

        def step():
            t = self.now()
            if t - last[0] >= 0.05:
                self.cmd(); last[0] = t
        self.spin_for(settle, step)

    def lifts(self, vals, settle=None, speed=0.008):   # slowest lift (DC, 8 mm/s); only the wait time
        """per-corner lift targets FL FR RL RR (m); waits until reached (lead screw 8 mm/s DC, 12 stepper) + 2 s."""
        js = self.latest.get('js')
        cur = conv_js(js)[1 + JS_NAMES.index(LIFT[0]):1 + JS_NAMES.index(LIFT[0]) + 4] if js is not None else [0.0] * 4
        move = max(abs(a - b) for a, b in zip(vals, cur)) if all(np.isfinite(cur)) else 0.08
        self.pub_lift.publish(self.F64A(data=[float(v) for v in vals]))
        self.spin_for(settle if settle is not None else move / speed + 3.0)
        self.pub_lift.publish(self.F64A(data=[float(v) for v in vals]))

    def destroy(self):
        self.node.destroy_node()


def js_arrays(rows):
    a = np.array(rows, float) if rows else np.zeros((0, 1 + 2 * len(JS_NAMES)))
    return dict(js_t=a[:, 0], js_p=a[:, 1:1 + len(JS_NAMES)], js_v=a[:, 1 + len(JS_NAMES):])


def imu_arrays(rec, units=('a', 'b', 'c')):
    out = {}
    for k in units:
        a = np.array(rec.get('imu_' + k, []), float).reshape(-1, 7)
        out[f'imu_{k}_t'] = a[:, 0]; out[f'imu_{k}_g'] = a[:, 1:4]; out[f'imu_{k}_a'] = a[:, 4:7]
    return out


def truth_arrays(rows):
    a = np.array(rows, float).reshape(-1, 8)
    return dict(truth_t=a[:, 0], truth_p=a[:, 1:4], truth_q=a[:, 4:8])


def incl_from_truth(q):
    """(roll, pitch) of the chassis from a world quaternion (x y z w) - the sim stand-in for the inclinometer."""
    from .geom import quat_to_R, R_to_rpy
    r, p, _y = R_to_rpy(quat_to_R(*q))
    return float(r), float(p)


def ask_incl(prompt):
    """real robot: type the inclinometer reading (deg) of the chassis datum."""
    sys.stdout.write(prompt + ' inclinometer roll pitch [deg] (empty = 0 0): '); sys.stdout.flush()
    s = sys.stdin.readline().strip()
    if not s:
        return 0.0, 0.0
    r, p = (float(v) for v in s.replace(',', ' ').split()[:2])
    return math.radians(r), math.radians(p)
