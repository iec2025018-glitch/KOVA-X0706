"""Test rig shared by the reconfig/BT experiments (run inside harness.sh; ROS_DOMAIN_ID 34 or RECONF_DOMAIN, GZ_PARTITION reconf_*).

Ground truth from gz /world/<w>/pose/info (model 'masqiller' = base_footprint, wheel links), teleport with
/world/<w>/set_pose, optional ground-truth odometry (planar TF odom -> base_footprint + /odom_gt), and a recorder of
the robot's own topics (IMU, joints, stability margin, wheel states, reconfig status, BT status).

Child processes (policy, BT, mapper, detector, ...) are started with start() and stopped with stop(), which only
signals PIDs whose /proc/<pid>/environ holds exactly our ROS_DOMAIN_ID and GZ_PARTITION.
"""
import json
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from tf2_ros import TransformBroadcaster
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.pose_pb2 import Pose
from gz.msgs.boolean_pb2 import Boolean

WORLD = os.environ.get('WORLD', 'validation_courses')
DOM, PART = os.environ.get('ROS_DOMAIN_ID', ''), os.environ.get('GZ_PARTITION', '')
HERE = os.path.dirname(os.path.realpath(__file__))
C = ['front_left', 'front_right', 'rear_left', 'rear_right']


def q2rpy(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def qrot(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def ours(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return bool(DOM and PART) and f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env


def start(cmd, name, tag=None):
    tag = tag or os.environ.get('TAG', 'x')
    log = open(os.path.join(HERE, 'logs', f'{name}_{tag}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def stop(p, wait=5.0):
    """SIGINT the process group of p (a child we started), then SIGKILL; each PID checked for our domain + partition."""
    if p is None or p.poll() is not None:
        return
    pids = [p.pid] + children(p.pid)
    for sig, dt in ((signal.SIGINT, wait), (signal.SIGKILL, 1.0)):
        alive = [q for q in pids if os.path.exists(f'/proc/{q}') and ours(q)]
        if not alive:
            break
        for q in alive:
            try:
                os.kill(q, sig)
            except OSError:
                pass
        t0 = time.time()
        while time.time() - t0 < dt and any(os.path.exists(f'/proc/{q}') for q in alive):
            time.sleep(0.1)
    try:
        p.wait(timeout=1)
    except Exception:  # noqa: BLE001
        pass


def children(pid):
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            st = open(f'/proc/{d}/stat').read()
            ppid = int(st.rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            continue
        if ppid == pid:
            out += [int(d)] + children(int(d))
    return out


def motor_pids():
    """PIDs of motor_model.py nodes in our ROS domain + GZ partition (the python process, not a `ros2 run` wrapper)."""
    out = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                cl = open(f'/proc/{d}/cmdline', 'rb').read()
            except OSError:
                continue
            if b'motor_model.py' in cl and b'ros2' not in cl.split(b'\0')[0] and ours(int(d)):
                out.append(int(d))
    return out


def restart_motor_model(variant='', name='motor_restart', tag=None):
    """Fresh battery / motor state (11 Dec, mix2): stop the running motor_model (our domain + partition only, verified
    PIDs: SIGINT, then SIGKILL) and start a new one with the yaml default config (variant '' = the yaml default, as
    the spawn's node). The motor model's BMS cut latches for the node's life, so without this one cut silently kills
    the drive for every later run of a campaign. Returns the new process (stop() it at the end)."""
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGKILL, 3.0)):    # 10 s: a clean DDS exit, SIGKILL only if hung
        pids = motor_pids()
        if not pids:
            break
        for q in pids:
            try:
                os.kill(q, sig)
            except OSError:
                pass
        t0 = time.time()
        while motor_pids() and time.time() - t0 < wait:
            time.sleep(0.2)
    if motor_pids():
        raise RuntimeError(f'old motor_model still alive: {motor_pids()}')
    cmd = ['ros2', 'run', 'swerve_sim_env', 'motor_model.py', '--ros-args', '-p', 'use_sim_time:=true']
    if variant:
        cmd += ['-p', f'variant:={variant}']
    return start(cmd, name, tag)


def restart_motor_model_healthy(rig, tag, variant='', attempts=3, timeout=90.0, log=print):
    """restart_motor_model + readiness check (11 Dec, mix3 INVALID: reactive / fixed_home ran 300 s with zero drive
    because the restarted node never came up: no /clock (no state), no /robot_description (no 'vehicle mass' line),
    while the readiness loop accepted a STALE /motor_model/state of the old node (soc 0.793) or just timed out and the
    run went on). Healthy = all of, measured only AFTER the old node is dead + 1.5 s of in-flight messages flushed:
      - >= 5 fresh /motor_model/state from the new node, sim time t advancing (it receives /clock),
        ah_used < 0.02 Ah and bms_cut false (a fresh battery, not the old node's state),
      - its log has 'vehicle mass from robot_description' (it receives the transient-local URDF),
      - >= 5 /wheel_controller/motor messages (it receives /wheel_controller/commands + /joint_states, and its output
        is seen by an older participant: the controller hand-off path).
    Retries `attempts` times with a fresh process. Returns (proc, info) when healthy, (None, reason) otherwise:
    the caller must then mark the run INVALID and must not drive."""
    reason = 'not started'
    for k in range(1, attempts + 1):
        try:
            p = restart_motor_model(variant=variant, name='motor_restart', tag=f'{tag}_a{k}')
        except RuntimeError as e:
            reason = str(e); log(f'MOTOR MODEL attempt {k}: {reason}'); time.sleep(5.0); continue
        time.sleep(1.5)                                   # in-flight messages of the old node arrive and are dropped
        rig.ms = {}; rig.ms_n = 0; rig.ms_t0 = None; rig.motor_out_n = 0
        t0 = time.time(); urdf = False; ok = False
        while time.time() - t0 < timeout:
            rig.cmd(); time.sleep(0.25)
            if p.poll() is not None:
                reason = f'motor_model process exited rc {p.returncode}'; break
            try:
                urdf = urdf or 'vehicle mass from robot_description' in open(p._log.name).read()
            except OSError:
                pass
            ms = rig.ms
            t_adv = rig.ms_t0 is not None and (ms.get('t') or 0.0) > rig.ms_t0
            fresh = (ms.get('ah_used') is not None and ms['ah_used'] < 0.02 and ms.get('bms_cut') is False)
            ok = rig.ms_n >= 5 and t_adv and fresh and urdf and rig.motor_out_n >= 5
            if ok:
                break
            reason = (f'state msgs {rig.ms_n} (t advancing {t_adv}, fresh battery {fresh}), robot_description {urdf}, '
                      f'/wheel_controller/motor msgs {rig.motor_out_n} after {time.time() - t0:.0f} s')
        if ok:
            return p, dict(attempt=k, soc=ms.get('soc'), v_batt=ms.get('v_batt'), wall_s=round(time.time() - t0, 1))
        log(f'MOTOR MODEL attempt {k}/{attempts} unhealthy: {reason}')
        stop(p, wait=10.0)
        time.sleep(5.0)
    return None, reason


class Rig(Node):
    def __init__(self, name='reconf_rig', gt_odom=False):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.js = {}
        self.imu = None
        self.margin = None
        self.guard_state = None
        self.wheel_states = None
        self.reconf = None
        self.bt = None
        self.pose = None
        self.links = {}
        self.events = []                       # (t, kind, data) recorded while self.recording
        self.recording = False
        self.p_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.p_w = self.create_publisher(Float64, '/track_width_offset', 10)
        self.p_h = self.create_publisher(Float64, '/ride_height', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Float64, '/stability/margin_deg', lambda m: self._set('margin', m.data), 10)
        self.create_subscription(String, '/stability/state', lambda m: self._set('guard_state', m.data), 10)
        self.create_subscription(String, '/terrain/wheel_states', self.on_ws, 10)
        self.create_subscription(String, '/reconfig/status', lambda m: self._set('reconf', m.data, True), 10)
        self.create_subscription(String, '/bt/status', lambda m: self._set('bt', m.data, True), 10)
        self.ms = {}                           # latest /motor_model/state (battery, BMS cut, temperatures, limits)
        self.ms_n = 0; self.ms_t0 = None       # message count / first sim t since the last reset (readiness check)
        self.motor_out_n = 0                   # /wheel_controller/motor messages (motor model -> wheel controller)
        self.create_subscription(String, '/motor_model/state', self.on_ms, 10)
        self.create_subscription(Float64MultiArray, '/wheel_controller/motor', self.on_motor_out, 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{WORLD}/pose/info', self.on_pose)
        self.gt_odom = gt_odom
        if gt_odom:
            self.tfb = TransformBroadcaster(self)
            self.p_odom = self.create_publisher(Odometry, '/odom_gt', 10)
            self.prev = None
            self.create_timer(0.02, self.pub_gt)

    # ---------------------------------------------------------------- inputs
    def _set(self, k, v, js=False):
        if js:
            try:
                v = json.loads(v)
            except ValueError:
                return
        setattr(self, k, v)
        if self.recording and k in ('margin', 'guard_state', 'reconf', 'bt'):
            self.events.append((self.now(), k, v))

    def on_js(self, m):
        for i, nm in enumerate(m.name):
            self.js[nm] = (m.position[i], m.velocity[i] if i < len(m.velocity) else 0.0,
                           m.effort[i] if i < len(m.effort) else float('nan'))

    def on_imu(self, m):
        q = m.orientation
        r, p, _ = q2rpy(q.w, q.x, q.y, q.z)
        self.imu = (r, p, m.angular_velocity.x, m.angular_velocity.y)

    def on_ms(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        self.ms = d
        self.ms_n += 1
        if self.ms_t0 is None:
            self.ms_t0 = d.get('t')

    def on_motor_out(self, _m):
        self.motor_out_n += 1

    def battery(self):
        """(v_batt, soc, bms_cut) from the motor model; (None, None, None) without one"""
        ms = self.ms
        return ms.get('v_batt'), ms.get('soc'), ms.get('bms_cut')

    def on_ws(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        self.wheel_states = d
        if self.recording:
            self.events.append((self.now(), 'ws', dict(states=d.get('states'), slip=[w.get('slip') for w in d.get('wheels', [])])))

    def on_pose(self, msg):
        links, mp = {}, None
        for p in msg.pose:
            if p.name == 'masqiller':
                mp = p
            elif p.name.endswith('_wheel'):
                links[p.name] = (p.position.x, p.position.y, p.position.z)
        if mp is None:
            return
        q = mp.orientation
        with self.lock:
            self.pose = dict(x=mp.position.x, y=mp.position.y, z=mp.position.z, q=(q.w, q.x, q.y, q.z),
                             rpy=q2rpy(q.w, q.x, q.y, q.z), t=time.time())
            self.links = links

    # ---------------------------------------------------------------- ground-truth odometry (planar)
    def pub_gt(self):
        with self.lock:
            p = self.pose
        if p is None:
            return
        t = self.get_clock().now()
        yaw = p['rpy'][2]
        tf = TransformStamped()
        tf.header.stamp = t.to_msg(); tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = p['x'], p['y']
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tfb.sendTransform(tf)
        o = Odometry()
        o.header = tf.header; o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = p['x'], p['y']
        o.pose.pose.orientation = tf.transform.rotation
        ts = t.nanoseconds * 1e-9
        if self.prev is not None and ts - self.prev[0] > 1e-3:
            dt = ts - self.prev[0]
            dx, dy = (p['x'] - self.prev[1]) / dt, (p['y'] - self.prev[2]) / dt
            dyaw = math.atan2(math.sin(yaw - self.prev[3]), math.cos(yaw - self.prev[3])) / dt
            c, s = math.cos(yaw), math.sin(yaw)
            o.twist.twist.linear.x, o.twist.twist.linear.y = c * dx + s * dy, -s * dx + c * dy
            o.twist.twist.angular.z = dyaw
        if self.prev is None or ts - self.prev[0] > 1e-3:
            self.prev = (ts, p['x'], p['y'], yaw)
        self.p_odom.publish(o)

    # ---------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def gt(self):
        with self.lock:
            return dict(self.pose) if self.pose else None

    def wheels(self):
        with self.lock:
            p, links = self.pose, dict(self.links)
        if p is None or any(f'{c}_wheel' not in links for c in C):
            return None
        out = []
        for c in C:
            v = qrot(p['q'], links[f'{c}_wheel'])
            out.append((p['x'] + v[0], p['y'] + v[1], p['z'] + v[2]))
        return out

    def width(self):
        return self.js.get('width_left_joint', (0.0,))[0], self.js.get('width_right_joint', (0.0,))[0]

    def lifts(self):
        return [self.js.get(f'{c}_lift_joint', (0.0,))[0] for c in C]

    def susp(self):
        return [self.js.get(f'{c}_suspension_joint', (0.0,))[0] for c in C]

    def cmd(self, vx=0.0, vy=0.0, wz=0.0):
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.p_cmd.publish(m)

    def set_pose(self, x, y, z, yaw, roll=0.0):
        """teleport; roll (rad, about the body x axis, applied before yaw) places the robot on a side slope"""
        req = Pose(); req.name = 'masqiller'
        req.position.x, req.position.y, req.position.z = x, y, z
        cy, sy, cr, sr = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(roll / 2), math.sin(roll / 2)
        req.orientation.w, req.orientation.x = cy * cr, cy * sr          # q = q_yaw * q_roll
        req.orientation.y, req.orientation.z = sy * sr, sy * cr
        ok, rep = self.gz.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 3000)
        return ok and rep.data

    def sleep(self, dt, cb=None, period=0.05):
        """sim-time sleep (rclpy is spun by a background executor); cb(t_rel) every `period` s of sim time."""
        t0 = self.now(); tl = t0; w0 = time.time()
        while self.now() - t0 < dt and time.time() - w0 < 60 * dt + 60:
            time.sleep(0.01)
            t = self.now()
            if cb and t - tl >= period:
                tl = t
                if cb(t - t0) is False:
                    return False
        return True

    def set_config(self, w, h, timeout=25.0, tol=0.003):
        """width offset w (m), ride height h (m); waits until reached (or timeout s of sim time)."""
        def cb(_):
            self.p_w.publish(Float64(data=float(w))); self.p_h.publish(Float64(data=float(h)))
            self.cmd()
            wl, wr = self.width()
            ok = abs(wl - w) < tol and abs(wr - w) < tol and all(abs(l - h) < tol for l in self.lifts())
            return not ok
        self.sleep(timeout, cb)


def spin_bg(node):
    from rclpy.executors import MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return ex
