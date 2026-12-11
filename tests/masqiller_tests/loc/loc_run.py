"""Localization evaluation run (inside harness.sh, ROS_DOMAIN_ID 31, GZ_PARTITION loc_*).

Starts: default localization (localization.launch.py, unchanged -> /odometry/filtered), terrain_proprioception
(read-only input of slip_odometry), eval_stack.launch.py (sources + EKF variants), optional rosbag of light topics.
Drives patterns with a pure-pursuit controller on Gazebo ground truth (the estimators under test never steer),
and logs ground truth + every estimate to data/<TAG>.jsonl for analyze.py.

Env:
  SCEN      comma list of pattern[:repeats], e.g. "square:2,fig8:2" | "ramp:2" | "wp:<name>"
  SPEED     m/s (default 0.35)
  DEPTH     depth topic for VO (default /camera/depth/image_noisy)
  FRAMES=1  save gray + depth frames at 10 Hz to data/<TAG>_frames (offline VO tuning / CPU bench)
  BAG=1     rosbag (mcap) of the light topics to data/<TAG>_bag
  EXTRA     JSON parameter overrides for eval_stack (per node name)
  SEGMENTS  JSON list of [name, x, y, z, yaw, pattern] to teleport between (one world, several drives); the
            estimator stack is restarted for each segment
  STALL_S   sim seconds without STALL_M of ground-truth progress (or 0.1 rad of turn) while driving = stall:
            the leg is abandoned (default 30; 0 = off). 11 Dec: ramp2/3/4 sat motor-stalled on the 4 deg ramp
            for the whole 600 s sim leg timeout, which at RTF ~0.2 outlasted TEST_TIMEOUT (rc 124, no REPORT).
  STALL_M   m (default 0.05)
  WALL_MARGIN  s: stop driving at TEST_TIMEOUT - WALL_MARGIN wall seconds after start (default 300) so the stack
            teardown, run.json and REPORT still happen; the summary is then marked truncated
"""
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

DOM = os.environ.get('ROS_DOMAIN_ID', '')
PART = os.environ.get('GZ_PARTITION', '')
assert DOM == '31' and PART.startswith('loc_'), (DOM, PART)
HERE = os.path.dirname(os.path.abspath(__file__))
TAG = os.environ.get('TAG', 'loc')
WORLD = os.environ.get('WORLD', 'loc_arena')
LOGS = os.path.join(HERE, 'logs')
DATA = os.path.join(HERE, 'data')
os.makedirs(DATA, exist_ok=True)

EST = ['/odometry/filtered', '/odometry/e_odom_fimu', '/odometry/e_slip', '/odometry/e_slip_lidar',
       '/odometry/e_slip_vis', '/odometry/fused', '/odom', '/odom_slip', '/lidar_odom', '/visual_odom']
TWIST_LOG = {'/odom': 10, '/odom_slip': 10, '/lidar_odom': 1, '/visual_odom': 1}   # decimation
INFO = ['/odom_slip/info', '/lidar_odom/info', '/visual_odom/info']
ATT = ['/imu/data', '/imu/data_filtered', '/imu/attitude_fused']   # roll/pitch sources (gz /imu/data = ground truth)
T_START = time.time()
# harness.sh runs us under `timeout ${TEST_TIMEOUT:-3600}` (the variable is inherited from its environment)
DEADLINE = T_START + float(os.environ.get('TEST_TIMEOUT', 3600)) - float(os.environ.get('WALL_MARGIN', 300))
STALL_S = float(os.environ.get('STALL_S', 30.0))
STALL_M = float(os.environ.get('STALL_M', 0.05))
_OUT = []                       # the jsonl handle, flushed on the error exit


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- process control (PID + domain checked)
def _children(pid):
    kids = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                ppid = int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, IndexError, ValueError):
            continue
        if ppid == pid:
            kids.append(int(d))
    return kids


def _tree(pid):
    out, todo = [], [pid]
    while todo:
        p = todo.pop()
        out.append(p)
        todo += _children(p)
    return out


def _ours(pid):
    try:
        with open(f'/proc/{pid}/environ', 'rb') as f:
            env = f.read().split(b'\0')
        return f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env
    except OSError:
        return False


def start(cmd, name):
    log = open(os.path.join(LOGS, f'{name}_{TAG}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def stop(p, grace=8.0, sig=signal.SIGINT):
    pids = [q for q in _tree(p.pid) if _ours(q)]
    for q in pids:
        try:
            os.kill(q, sig)
        except OSError:
            pass
    end = time.time() + grace
    while time.time() < end and any(os.path.exists(f'/proc/{q}') and _ours(q) for q in pids):
        time.sleep(0.3)
    for q in pids + [q for q in _tree(p.pid) if _ours(q)]:
        if os.path.exists(f'/proc/{q}') and _ours(q):
            try:
                os.kill(q, signal.SIGKILL)
            except OSError:
                pass
    try:
        p.wait(timeout=3)
    except Exception:
        pass
    p._log.close()


def proc_cpu(names):
    """cumulative CPU seconds per process whose cmdline contains one of names (our domain only)."""
    tck = os.sysconf('SC_CLK_TCK')
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or not _ours(int(d)):
            continue
        try:
            cmd = open(f'/proc/{d}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
            st = open(f'/proc/{d}/stat').read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        for n in names:
            if n in cmd:
                key = n
                m = re.search(r'__node:=(\S+)', cmd)
                if m:
                    key = m.group(1)
                out[key] = out.get(key, 0.0) + (int(st[11]) + int(st[12])) / tck
    return out


# ---------------------------------------------------------------- ground truth (gz-transport, no bridge)
class GroundTruth:
    def __init__(self, world, log):
        from gz.msgs.pose_v_pb2 import Pose_V
        from gz.transport import Node as GzNode
        self.last = None
        self.log = log
        self.t_log = -1.0
        self.lock = threading.Lock()
        self.n = GzNode()
        self.n.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.cb)

    def cb(self, m):
        for p in m.pose:
            if p.name == 'masqiller':
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
                roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
                with self.lock:
                    self.last = (t, p.position.x, p.position.y, p.position.z, roll, pitch, yaw)
                    if t - self.t_log >= 0.02:
                        self.t_log = t
                        self.log(['gt', round(t, 4), round(p.position.x, 5), round(p.position.y, 5),
                                  round(p.position.z, 5), round(roll, 5), round(pitch, 5), round(yaw, 5)])
                return

    def get(self):
        with self.lock:
            return self.last


# ---------------------------------------------------------------- ROS side
class Run(Node):
    def __init__(s, out):
        super().__init__('loc_run', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.out = out
        s.lock = threading.Lock()
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.last = {}
        s.cnt = {}
        s.t_pose = {}
        for topic in EST:
            s.create_subscription(Odometry, topic, lambda m, t=topic: s.on_odom(t, m), 50)
        for topic in INFO:
            s.create_subscription(String, topic, lambda m, t=topic: s.w(['info', t, m.data]), 20)
        s.create_subscription(String, '/terrain/wheel_states', s.on_ws, 10)
        from sensor_msgs.msg import Imu
        s.t_att = {}
        for topic in ATT:
            s.create_subscription(Imu, topic, lambda m, t=topic: s.on_att(t, m), qos_profile_sensor_data)
        s.t_ws = -1.0
        s.frames = None
        if os.environ.get('FRAMES') == '1':
            s.frames = os.path.join(DATA, f'{TAG}_frames')
            os.makedirs(s.frames, exist_ok=True)
            s.depth = []
            s.color = []
            s.flock = threading.Lock()
            s.t_frame = -1.0
            s.create_subscription(Image, os.environ.get('DEPTH', '/camera/depth/image_noisy'), s.on_depth,
                                  qos_profile_sensor_data)
            s.create_subscription(Image, '/camera/image_raw', s.on_color, qos_profile_sensor_data)
            s.create_subscription(CameraInfo, '/camera/camera_info', lambda m: s.on_ci('color', m), 2)
            s.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: s.on_ci('depth', m), 2)
            s.ci = {}

    def w(s, rec):
        line = json.dumps(rec)
        with s.lock:
            s.out.write(line + '\n')

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_att(s, topic, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if t - s.t_att.get(topic, -1.0) < 0.05 or m.orientation_covariance[0] < 0:
            return
        s.t_att[topic] = t
        q = m.orientation
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        s.w(['att', topic, round(t, 4), round(roll, 6), round(pitch, 6)])

    def on_ws(s, m):
        t = s.now()
        if t - s.t_ws >= 0.2:
            s.t_ws = t
            try:
                d = json.loads(m.data)
                s.w(['ws', round(t, 3), [[w['state'], w['slip']] for w in d['wheels']]])
            except (ValueError, KeyError):
                pass

    def on_odom(s, topic, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        p = m.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        s.last[topic] = (t, p.position.x, p.position.y, yaw)
        if t - s.t_pose.get(topic, -1.0) >= 0.1:
            s.t_pose[topic] = t
            s.w(['pose', topic, round(t, 4), round(p.position.x, 5), round(p.position.y, 5), round(yaw, 5)])
        k = TWIST_LOG.get(topic)
        if k:
            c = s.cnt.get(topic, 0)
            s.cnt[topic] = c + 1
            if c % k == 0:
                tw = m.twist.twist
                cv = m.twist.covariance
                s.w(['tw', topic, round(t, 4), round(tw.linear.x, 5), round(tw.linear.y, 5), round(tw.angular.z, 5),
                     cv[0], cv[7], cv[35], cv[1]])

    # frames for offline VO work
    def on_ci(s, k, m):
        if k not in s.ci:
            s.ci[k] = dict(k=list(m.k), w=m.width, h=m.height, frame=m.header.frame_id)
            json.dump(s.ci, open(os.path.join(s.frames, 'camera_info.json'), 'w'))

    def on_depth(s, m):
        with s.flock:
            s.depth.append(m)
            s.depth = s.depth[-6:]
        s.pair_frames()

    def on_color(s, m):
        with s.flock:
            s.color.append(m)
            s.color = s.color[-6:]
        s.pair_frames()

    def pair_frames(s):
        """Pair colour + depth with the same stamp on whichever arrives SECOND. depth_noise.py output lags the colour
        by more than the 0.02 s tolerance, and the previous depth is a whole frame (0.033 s) older, so the old pairing
        on colour arrival only never found a depth (dev1/ramp1 saved 0 frames)."""
        import cv2
        st = lambda x: x.header.stamp.sec + 1e-9 * x.header.stamp.nanosec  # noqa: E731
        pair = None
        with s.flock:
            for m in s.color:
                t = st(m)
                if t - s.t_frame < 0.099:
                    continue
                best = min(s.depth, key=lambda d: abs(st(d) - t), default=None)
                if best is not None and abs(st(best) - t) <= 0.02:
                    pair = (t, m, best)
                    s.t_frame = t
                    s.color = [c for c in s.color if st(c) > t]
                    break
        if pair is None:
            return
        t, m, best = pair
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        d = np.frombuffer(best.data, np.float32).reshape(best.height, best.step // 4)[:, :best.width]
        dm = np.where(np.isfinite(d), np.clip(d * 1000, 0, 65535), 0).astype(np.uint16)
        name = f'{t:.4f}'
        cv2.imwrite(os.path.join(s.frames, f'g_{name}.png'), gray)
        cv2.imwrite(os.path.join(s.frames, f'd_{name}.png'), dm)


# ---------------------------------------------------------------- paths
def square(x0, y0, yaw0, side=4.0, laps=1):
    c, s_ = math.cos(yaw0), math.sin(yaw0)
    pts = []
    for _ in range(laps):
        for (a, b) in ((0, 0), (side, 0), (side, side), (0, side)):
            pts.append((x0 + c * a - s_ * b, y0 + s_ * a + c * b))
    pts.append((x0, y0))
    return densify(pts), [1] * 1


def fig8(x0, y0, yaw0, a=3.0, loops=1):
    pts = []
    rot = yaw0 - math.pi / 4
    c, s_ = math.cos(rot), math.sin(rot)
    for k in range(loops):
        for t in np.linspace(0, 2 * math.pi, 240, endpoint=False):
            px, py = a * math.sin(t), a * math.sin(t) * math.cos(t)
            pts.append((x0 + c * px - s_ * py, y0 + s_ * px + c * py))
    pts.append((x0, y0))
    return pts, [1]


def densify(pts, step=0.05):
    out = [pts[0]]
    for (xa, ya), (xb, yb) in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.hypot(xb - xa, yb - ya) / step))
        for i in range(1, n + 1):
            out.append((xa + (xb - xa) * i / n, ya + (yb - ya) * i / n))
    return out


class Driver:
    def __init__(s, n, gt, speed):
        s.n, s.gt, s.v = n, gt, speed

    def pub(s, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        s.n.cmd.publish(t)

    def hold(s, secs):
        t0 = s.n.now()
        while s.n.now() - t0 < secs and time.time() < DEADLINE:
            s.pub(0.0, 0.0)
            time.sleep(0.05)

    def follow(s, path, direction=1, look=0.45, tol=0.15, timeout=600.0, leg=''):
        """pure pursuit on ground truth; rotates in place when the target is > 60 deg off.
        Returns 'ok' | 'stall' (no progress for STALL_S sim s) | 'timeout' (sim) | 'wall' (DEADLINE)."""
        path = np.asarray(path)
        seglen = np.r_[0, np.cumsum(np.hypot(*np.diff(path, axis=0).T))]
        i_near = 0
        t0 = s.n.now()
        tw = time.time()
        v_cmd = 0.0
        status = 'timeout'
        ref = None                      # (t, x, y, yaw) of the last progress
        while s.n.now() - t0 < timeout:
            if time.time() >= DEADLINE:
                status = 'wall'
                break
            g = s.gt.get()
            if g is None:
                time.sleep(0.05)
                continue
            _, x, y, _, _, _, yaw = g
            tn = s.n.now()
            if ref is None or math.hypot(x - ref[1], y - ref[2]) >= STALL_M or abs(wrap(yaw - ref[3])) >= 0.1:
                ref = (tn, x, y, yaw)
            elif STALL_S > 0 and tn - ref[0] > STALL_S:
                status = 'stall'
                break
            hd = yaw if direction > 0 else wrap(yaw + math.pi)
            # progress: nearest point within a forward window
            win = path[i_near:i_near + 60]
            i_near += int(np.argmin(np.hypot(win[:, 0] - x, win[:, 1] - y)))
            if i_near >= len(path) - 1 and math.hypot(path[-1, 0] - x, path[-1, 1] - y) < tol:
                status = 'ok'
                break
            j = int(np.searchsorted(seglen, seglen[i_near] + look))
            j = min(j, len(path) - 1)
            tx, ty = path[j]
            dist_end = seglen[-1] - seglen[i_near] + math.hypot(path[-1, 0] - x, path[-1, 1] - y) * (j == len(path) - 1)
            a = wrap(math.atan2(ty - y, tx - x) - hd)
            if abs(a) > math.radians(60):
                v_cmd = 0.0
                wz = max(-0.8, min(0.8, 1.5 * a))
                s.pub(0.0, wz)
            else:
                v_t = s.v * min(1.0, max(0.15, dist_end / 0.6))
                v_cmd = min(v_t, v_cmd + 0.5 * 0.05)          # 0.5 m/s^2 ramp
                L = max(math.hypot(tx - x, ty - y), 0.2)
                wz = 2 * v_cmd * math.sin(a) / L
                s.pub(direction * v_cmd * max(0.3, math.cos(a)), wz)
            # pace at ~20 Hz wall clock
            tw += 0.05
            time.sleep(max(0.0, tw - time.time()))
        s.pub(0.0, 0.0)
        g = s.gt.get()
        s.n.w(['leg', leg, status, round(t0, 4), round(s.n.now(), 4),
               [round(g[1], 4), round(g[2], 4), round(g[3], 4)] if g else None])
        if status != 'ok':
            print(f'    leg {leg or "-"}: {status} after {s.n.now() - t0:.1f} s sim at '
                  f'{"(%.3f, %.3f, z %.3f)" % g[1:4] if g else "?"}, {time.time() - T_START:.0f} s wall', flush=True)
        return status


# ---------------------------------------------------------------- stack
def launch_stack(extra):
    depth = os.environ.get('DEPTH', '/camera/depth/image_noisy')
    procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true', 'scan:=false',
                    'tof:=false', 'lidar:=2d'], 'locdefault'),
             start(['ros2', 'launch', 'masqiller_recovery', 'terrain_proprioception.launch.py', 'sim:=true',
                    f"imu_topic:={os.environ.get('PROPRIO_IMU', '/imu/data_filtered')}"], 'proprio'),
             start(['ros2', 'launch', os.path.join(HERE, 'eval_stack.launch.py'), f'depth_topic:={depth}',
                    f'extra_params:={extra}'], 'evalstack')]
    return procs


def wait_topics(n, topics, secs=90):
    t_end = time.time() + secs
    while time.time() < t_end:
        if all(t in n.last for t in topics):
            return True
        time.sleep(0.5)
    return False


def set_pose(world, x, y, z, yaw):
    req = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                       capture_output=True, text=True, timeout=30)
    return 'true' in r.stdout


def drive_pattern(drv, gt, pat, out_w, speed):
    if pat.startswith('wp@'):      # inline waypoints, start frame: "wp@20 0|20 -20|0 -20|0 0"
        os.environ['WP'] = ';'.join(p.replace(' ', ',') for p in pat[3:].split('|'))
        pat = 'wp'
    name, _, rep = pat.partition(':')
    rep = int(rep) if rep.isdigit() else 1
    g = gt.get()
    _, x0, y0, _, _, _, yaw0 = g
    if name == 'square':
        path, _ = square(x0, y0, yaw0, side=float(os.environ.get('SIDE', 4.0)), laps=rep)
        return drv.follow(path, leg='square')
    elif name == 'fig8':
        path, _ = fig8(x0, y0, yaw0, a=float(os.environ.get('FIG8_A', 3.0)), loops=rep)
        return drv.follow(path, leg='fig8')
    elif name == 'ramp':           # loc_arena: up the ramp onto the platform and back down in reverse
        st = 'ok'
        for k in range(rep):
            # stop halfway up for a static-on-slope attitude sample, then on to the platform
            st = drv.follow(densify([(gt.get()[1], -6.0), (-6.0, -6.0)]), leg=f'up_half{k}')
            if st == 'ok':
                drv.hold(6.0)
                st = drv.follow(densify([(gt.get()[1], -6.0), (-2.3, -6.0)]), leg=f'up_top{k}')
                drv.hold(2.0)
            if st == 'wall':
                return st
            # uphill stall (motor limit): still drive back down, so the log has a descent, then stop repeating
            sd = drv.follow(densify([(gt.get()[1], -6.0), (-10.0, -6.0)]), direction=-1, leg=f'down{k}')
            drv.hold(2.0)
            if st != 'ok' or sd != 'ok':
                return st if st != 'ok' else sd
        return st
    elif name == 'wp':             # waypoints (relative to the start pose, in the start frame): env WP "x,y;x,y;..."
        c, s_ = math.cos(yaw0), math.sin(yaw0)
        rel = [tuple(map(float, p.split(','))) for p in os.environ['WP'].split(';')]
        pts = [(x0, y0)] + [(x0 + c * a - s_ * b, y0 + s_ * a + c * b) for a, b in rel]
        return drv.follow(densify(pts), timeout=float(os.environ.get('WP_TIMEOUT', 1500)), leg='wp')
    elif name == 'straight':
        return drv.follow(densify([(x0, y0), (x0 + rep * math.cos(yaw0), y0 + rep * math.sin(yaw0))]), leg='straight')
    else:
        raise ValueError(name)


def main():
    out = open(os.path.join(DATA, f'{TAG}.jsonl'), 'w')
    _OUT.append(out)
    rclpy.init()
    n = Run(out)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    gt = GroundTruth(WORLD, n.w)
    speed = float(os.environ.get('SPEED', 0.35))
    drv = Driver(n, gt, speed)
    extra = os.environ.get('EXTRA', '{}')
    segs = json.loads(os.environ['SEGMENTS']) if os.environ.get('SEGMENTS') else \
        [['main', None, None, None, None, os.environ.get('SCEN', 'square:1')]]
    summary = dict(tag=TAG, world=WORLD, speed=speed, segments=[], truncated=False, stall_s=STALL_S)
    bag = None
    if os.environ.get('BAG') == '1':
        bag = start(['ros2', 'bag', 'record', '-s', 'mcap', '-o', os.path.join(DATA, f'{TAG}_bag'), '--topics', '/scan',
                     '/joint_states', '/imu/data_fused', '/imu/data', '/imu/data_filtered', '/odom', '/odom_slip',
                     '/terrain/wheel_states', '/motor_model/state', '/tf_static', '/camera/camera_info',
                     '/camera/depth/camera_info', '/lidar_odom', '/visual_odom', '/imu/attitude_fused'], 'bag')
    t_wall0 = time.time()
    while gt.get() is None and time.time() - t_wall0 < 60:
        time.sleep(0.5)
    for sname, x, y, z, yaw, scen in segs:
        if x is not None:
            n.cmd.publish(Twist())
            ok = set_pose(WORLD, x, y, z, yaw)
            print(f'segment {sname}: teleport to ({x}, {y}, {z}, {yaw}) ok={ok}', flush=True)
            time.sleep(1.0)
        drv.hold(3.0)                                  # settle (sim time)
        n.last.clear()
        procs = launch_stack(extra)
        okw = wait_topics(n, ['/odometry/filtered', '/odometry/fused', '/odom_slip'], 150)
        drv.hold(4.0)                                  # sources initialise (LO map, VO keyframe, IMU bias)
        cpu0, w0, ts0 = proc_cpu(['slip_odometry', 'lidar_odometry', 'visual_odometry', 'imu_fusion', 'ekf_node',
                                  'swerve_odometry', 'terrain_proprioception']), time.time(), n.now()
        print(f'segment {sname}: stack up={okw} topics={sorted(n.last)}', flush=True)
        n.w(['seg', sname, 'start', round(n.now(), 4), scen])
        pst = {}
        for pat in scen.split(','):
            tp = n.now()
            n.w(['pat', pat, 'start', round(tp, 4)])
            st = drive_pattern(drv, gt, pat, n.w, speed) or 'ok'
            drv.hold(1.5)
            n.w(['pat', pat, 'end', round(n.now(), 4), st])
            pst[pat] = st
            print(f'  {pat}: {st}, {n.now() - tp:.1f} s sim, {time.time() - t_wall0:.0f} s wall', flush=True)
            if st == 'wall':
                summary['truncated'] = True
                break
        cpu1, w1, ts1 = proc_cpu(['slip_odometry', 'lidar_odometry', 'visual_odometry', 'imu_fusion', 'ekf_node',
                                  'swerve_odometry', 'terrain_proprioception']), time.time(), n.now()
        cpu = {k: dict(cpu_s=round(cpu1[k] - cpu0.get(k, 0.0), 2),
                       pct_of_core_wall=round(100 * (cpu1[k] - cpu0.get(k, 0.0)) / (w1 - w0), 1),
                       pct_of_core_per_sim_s=round(100 * (cpu1[k] - cpu0.get(k, 0.0)) / max(ts1 - ts0, 1e-3), 1))
               for k in cpu1}
        rtf = (ts1 - ts0) / (w1 - w0)
        n.w(['seg', sname, 'end', round(n.now(), 4), dict(cpu=cpu, rtf=round(rtf, 3))])
        summary['segments'].append(dict(name=sname, scen=scen, rtf=round(rtf, 3), cpu=cpu, stack_up=okw, status=pst))
        print(f'segment {sname}: rtf {rtf:.2f} cpu {json.dumps(cpu)}', flush=True)
        for p in procs[::-1]:
            stop(p)
        if summary.get('truncated'):
            print('wall budget reached (TEST_TIMEOUT - WALL_MARGIN): remaining segments skipped', flush=True)
            break
    if bag:
        stop(bag)
    out.flush()
    json.dump(summary, open(os.path.join(HERE, 'results', f'{TAG}_run.json'), 'w'), indent=1)
    print('REPORT', json.dumps(summary), flush=True)
    os._exit(0)


if __name__ == '__main__':
    try:
        main()
    except BaseException:
        # e.g. harness `timeout` SIGTERM -> rclpy shuts the context down -> publish raises. Leave without interpreter
        # teardown: gz-transport's C++ thread otherwise calls into half-finalised Python (cb_deserialize TypeError ->
        # std::terminate), which is what buried the real cause of ramp2/3/4. harness.sh cleans up the processes.
        import traceback
        traceback.print_exc()
        for f in _OUT:
            try:
                f.flush()
            except Exception:
                pass
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(3)
