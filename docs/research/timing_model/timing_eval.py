#!/usr/bin/env python3
"""Timing-model evaluation driver (research/timing_model). Runs inside harness.sh (domain 107, GZ_PARTITION timing_*).

For every variant (timing profile + JSON overrides, switched at run time on /teensy_emulator and /timing_relay; the
session started with timing:=off has the single variant 'off') it runs, on world timing_arena:
  square    open loop: 4 x (1.5 m forward at 0.3 m/s, 90 deg turn at 0.8 rad/s)         -> EKF drift, wheel lags, lidar
  spin      2 turns in place at 1.0 rad/s                                               -> EKF yaw drift, lidar skew
  pursuit   closed loop pure pursuit on /odometry/filtered around a 1.5 m square at the Nav2 controller rate (10 Hz;
            pursuit20: 20 Hz)                                                           -> path tracking error
  guard     slope lane (15 deg board), 0.2 m/s up until stability_guard stops the robot -> reaction time
Everything is recorded (receipt time in SIM time + header stamps) to data/<TAG>.jsonl; GT comes from gt_logger.py.
Env: TAG, VARIANTS (comma list of names from VARIANT_DEFS, default all for a timing session), SCEN (comma list).
"""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64, Float64MultiArray, String

HERE = os.path.dirname(os.path.abspath(__file__))
DOM = os.environ.get('ROS_DOMAIN_ID', '')
PART = os.environ.get('GZ_PARTITION', '')
assert DOM == '107' and PART.startswith('timing_'), (DOM, PART)
TAG = os.environ['TAG']
PROFILE = os.environ.get('PROFILE', 'off')
WORLD = 'timing_arena'
NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')

VARIANT_DEFS = {   # name: (profile, overrides)
    'pass': ('passthrough', ''),
    'real': ('realistic', ''),
    'real_s2': ('realistic', '{"seed": 2}'),
    'x2_link_up': ('realistic', '{"link": {"latency_up": [0.004, 0.010]}}'),
    'x2_link_down': ('realistic', '{"link": {"latency_down": [0.004, 0.010]}}'),
    'x2_frame': ('realistic', '{"link": {"frame_rate": 50.0}}'),
    'x2_encwin': ('realistic', '{"teensy": {"enc_window": 0.040}}'),
    'x2_jetson': ('realistic', '{"jetson": {"cycle_hz": 50.0, "cycle_jitter": 0.002}}'),
    'x2_imu': ('realistic', '{"imu": {"filter_delay": 0.006}, "teensy": {"stamp_sync_offset": 0.001}}'),
    'x2_drop': ('realistic', '{"link": {"drop_up": 0.02, "drop_down": 0.02}}'),
    'x2_lidar': ('realistic', '{"lidar": {"latency": [0.010, 0.030], "scan_period": 0.3636}}'),
    'stress': ('stress', ''),
}
SCEN_ALL = ('square', 'spin', 'pursuit', 'pursuit20', 'guard')
SCEN_SENS = ('square', 'spin', 'pursuit', 'guard')
ARENA_START = (0.0, -0.75, 0.12, 0.0)
SLOPE_START = (0.0, -6.0, 0.12, 0.0)


def ours(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env


def start(cmd, name):
    log = open(os.path.join(HERE, 'logs', f'{name}_{TAG}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def stop(p):
    pids = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                if os.getpgid(int(d)) == p.pid and ours(int(d)):
                    pids.append(int(d))
            except OSError:
                pass
    for q in pids:
        try: os.kill(q, signal.SIGINT)
        except OSError: pass
    end = time.time() + 8
    while time.time() < end and any(os.path.exists(f'/proc/{q}') for q in pids):
        time.sleep(0.3)
    for q in pids:
        if os.path.exists(f'/proc/{q}') and ours(q):
            try: os.kill(q, signal.SIGKILL)
            except OSError: pass
    p._log.close()


def set_pose(x, y, z, yaw):
    req = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                         capture_output=True, text=True, timeout=30)
    return 'true' in out.stdout


def st(h):
    return round(h.stamp.sec + h.stamp.nanosec * 1e-9, 5)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Rec(Node):
    def __init__(s):
        super().__init__('timing_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.buf = []; s.lock = threading.Lock()
        s.scans_on = False
        s.ekf = None
        s.guard_state = ''; s.margin = None
        s.cmd = s.create_publisher(Twist, '/cmd_vel_raw', 10)
        sub = s.create_subscription
        for topic, kind in (('/joint_states', 'js'), ('/sim_true/joint_states', 'jst')):
            sub(JointState, topic, lambda m, k=kind: s.on_js(k, m), 100)
        for topic, kind in (('/imu/data', 'imu'), ('/sim_true/imu/data', 'imut'), ('/imu/a/data', 'imua'),
                            ('/sim_true/imu/a/data', 'imuat')):
            sub(Imu, topic, lambda m, k=kind: s.add(k, [st(m.header), round(m.angular_velocity.z, 5)]), 200)
        for topic, kind in (('/odometry/filtered', 'ekf'), ('/odometry/ekf_lag', 'ekf_lag'),
                            ('/odometry/ekf_pred', 'ekf_pred'), ('/odom', 'odom')):
            sub(Odometry, topic, lambda m, k=kind: s.on_odom(k, m), 100)
        for topic, kind in (('/wheel_controller/commands', 'wcmd'), ('/sim_true/wheel_controller/commands', 'wcmdt'),
                            ('/steering_controller/commands', 'scmd'),
                            ('/sim_true/steering_controller/commands', 'scmdt')):
            sub(Float64MultiArray, topic, lambda m, k=kind: s.add(k, [round(v, 4) for v in m.data]), 50)
        sub(Twist, '/cmd_vel', lambda m: s.add('cmdg', [round(m.linear.x, 4), round(m.linear.y, 4),
                                                         round(m.angular.z, 4)]), 20)
        sub(String, '/stability/state', s.on_gstate, 20)
        sub(Float64, '/stability/margin_deg', s.on_margin, 20)
        sub(String, '/timing/teensy_stats', lambda m: s.add('tstats', m.data), 5)
        sub(String, '/timing/relay_stats', lambda m: s.add('rstats', m.data), 5)
        for topic, kind in (('/scan', 'scan'), ('/sim_true/scan', 'scant')):
            sub(LaserScan, topic, lambda m, k=kind: s.on_scan(k, m), 10)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def add(s, k, d):
        with s.lock:
            s.buf.append((s.now(), k, d))

    def on_js(s, k, m):
        idx = {n: i for i, n in enumerate(m.name)}
        try:
            wv = [round(m.velocity[idx[n + '_wheel_joint']], 4) for n in NAMES]
            wp = [round(m.position[idx[n + '_wheel_joint']], 5) for n in NAMES]
            sp = [round(m.position[idx[n + '_steer_joint']], 5) for n in NAMES]
        except (KeyError, IndexError):
            return
        s.add(k, [st(m.header), wv, wp, sp])

    def on_odom(s, k, m):
        p, t = m.pose.pose, m.twist.twist
        d = [st(m.header), round(p.position.x, 5), round(p.position.y, 5), round(yaw_of(p.orientation), 5),
             round(t.linear.x, 4), round(t.linear.y, 4), round(t.angular.z, 4)]
        if k == 'ekf':
            s.ekf = d
        s.add(k, d)

    def on_gstate(s, m):
        if m.data != s.guard_state:
            s.add('gstate', m.data)
        s.guard_state = m.data

    def on_margin(s, m):
        s.margin = m.data
        s.add('gmargin', round(m.data, 3))

    def on_scan(s, k, m):
        if not s.scans_on:
            return
        r = [int(round(v * 1000)) if math.isfinite(v) else -1 for v in m.ranges]
        s.add(k, [st(m.header), round(m.scan_time, 5), round(m.time_increment, 8), m.angle_min, m.angle_increment, r])

    def drain(s):
        with s.lock:
            b, s.buf = s.buf, []
        return b


def main():
    rclpy.init()
    n = Rec()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    out = open(os.path.join(HERE, 'data', f'{TAG}.jsonl'), 'w')
    t_end = time.time() + 180
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        time.sleep(0.5)
    ekf_files = {}
    base = open(os.path.expanduser('~/ros2_ws/src/masqiller_navigation/config/ekf.yaml')).read()
    for name, extra in (('ekf_lag', {'smooth_lagged_data': True, 'history_length': 0.5, 'publish_tf': False}),
                        ('ekf_pred', {'smooth_lagged_data': True, 'history_length': 0.5, 'publish_tf': False,
                                      'predict_to_current_time': True})):
        txt = base.replace('ekf_filter_node:', f'{name}:', 1)
        txt = txt.replace('    publish_tf: true\n', '')
        txt = txt.replace('  ros__parameters:\n', '  ros__parameters:\n' + ''.join(
            f'    {k}: {json.dumps(v)}\n' for k, v in extra.items()), 1)
        f = os.path.join(HERE, 'data', f'{name}_{TAG}.yaml'); open(f, 'w').write(txt); ekf_files[name] = f
    procs = [start(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true', 'scan:=false',
                    'tof:=false', 'lidar:=2d'], 'loc'),
             start(['python3', os.path.join(HERE, 'gt_logger.py'), os.path.join(HERE, 'data', f'{TAG}_gt.jsonl')], 'gt')]
    for name, f in ekf_files.items():
        procs.append(start(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', f'__node:={name}',
                            '--params-file', f, '-p', 'use_sim_time:=true',
                            '-r', f'odometry/filtered:=/odometry/{name}'], name))
    procs.append(start(['ros2', 'run', 'masqiller_navigation', 'lifecycle_activate.py', '--ros-args', '-p',
                        "node_names:=['ekf_lag', 'ekf_pred']"], 'ekf_act'))
    guard = [None]

    def start_guard(stop_deg, warn_deg):
        if guard[0] is not None:
            stop(guard[0])
        guard[0] = start(['ros2', 'run', 'masqiller_description', 'stability_guard.py', '--ros-args',
                          '-p', 'use_sim_time:=true', '-p', f'stop_deg:={stop_deg}', '-p', f'warn_deg:={warn_deg}',
                          '-r', '/cmd_vel:=/cmd_vel_raw', '-r', '/cmd_vel_safe:=/cmd_vel',
                          '-r', '/track_width_offset_safe:=/guard_width_unused'], 'guard')

    def mark(ev, **kw):
        n.add('mark', dict(ev=ev, **kw))

    def flush():
        for t, k, d in n.drain():
            out.write(json.dumps([round(t, 5), k, d]) + '\n')
        out.flush()

    def drive(dt, v=(0, 0, 0)):
        t0 = n.now()
        while n.now() - t0 < dt:
            m = Twist(); m.linear.x, m.linear.y, m.angular.z = map(float, v)
            n.cmd.publish(m)
            time.sleep(0.01)
        flush()

    def sim_wait(dt):
        t0 = n.now()
        while n.now() - t0 < dt:
            time.sleep(0.05)

    # ---- guard thresholds from the flat margin (worst edge, robot at rest)
    start_guard(5.0, 15.0)
    t0 = time.time()
    while (n.margin is None or n.ekf is None) and time.time() - t0 < 240:
        time.sleep(0.5)
    sim_wait(2.0)
    flat = n.margin
    stop_deg = round(flat - 7.0, 2) if flat else 28.0
    start_guard(stop_deg, stop_deg + 0.5)
    mark('guard_cfg', flat_margin=flat, stop_deg=stop_deg)
    t0 = time.time()
    while n.count_publishers('/cmd_vel') == 0 and time.time() - t0 < 60:
        time.sleep(0.5)
    sim_wait(3.0)
    flush()
    print(f'flat margin {flat}, guard stop at {stop_deg} deg', flush=True)

    if PROFILE == 'off':
        variants = ['off']
    else:
        variants = os.environ.get('VARIANTS', ','.join(VARIANT_DEFS)).split(',')
    scen_env = os.environ.get('SCEN', '')
    clients = [AsyncParameterClient(n, 'teensy_emulator'), AsyncParameterClient(n, 'timing_relay')]

    def set_variant(v):
        if v == 'off':
            return True
        prof, ov = VARIANT_DEFS[v]
        ok = True
        for c in clients:
            c.wait_for_services(timeout_sec=20.0)
            f = c.set_parameters([Parameter('profile', value=prof), Parameter('overrides', value=ov)])
            t0 = time.time()
            while not f.done() and time.time() - t0 < 20:
                time.sleep(0.05)
            ok = ok and f.done() and all(r.successful for r in f.result().results)
        return ok

    for v in variants:
        ok = set_variant(v)
        print(f'{time.strftime("%T")} variant {v} set={ok}', flush=True)
        scens = scen_env.split(',') if scen_env else (SCEN_ALL if v in ('off', 'pass', 'real') else SCEN_SENS)
        for sc in scens:
            pose = SLOPE_START if sc == 'guard' else ARENA_START
            drive(0.5)
            tp = set_pose(*pose)
            sim_wait(2.5)
            drive(1.0)
            n.scans_on = sc in ('square', 'spin')
            mark('start', variant=v, scen=sc, set_pose=tp)
            wall0 = time.time(); s0 = n.now()
            if sc == 'square':
                for _ in range(4):
                    drive(5.0, (0.3, 0, 0)); drive(0.8)
                    drive(math.pi / 2 / 0.8, (0, 0, 0.8)); drive(0.8)
                drive(1.5)
            elif sc == 'spin':
                drive(4 * math.pi / 1.0, (0, 0, 1.0)); drive(2.0)
            elif sc.startswith('pursuit'):
                pursuit(n, drive, rate=20.0 if sc == 'pursuit20' else 10.0, mark=mark, flush=flush)
                drive(1.5)
            elif sc == 'guard':
                t1 = n.now()
                while n.now() - t1 < 9.0:
                    drive(0.05, (0.2, 0, 0))
                drive(1.0); drive(3.0, (-0.2, 0, 0)); drive(1.0)
            n.scans_on = False
            mark('end', variant=v, scen=sc, rtf=round((n.now() - s0) / max(time.time() - wall0, 1e-3), 3))
            flush()
            print(f'{time.strftime("%T")}   {sc} done (rtf {(n.now() - s0) / max(time.time() - wall0, 1e-3):.2f})',
                  flush=True)
    drive(0.5)
    flush()
    for p in procs + ([guard[0]] if guard[0] else []):
        stop(p)
    out.close()
    rclpy.try_shutdown()
    # rc 139 at interpreter teardown (run 'off', 2026-12-11) after all data was written: skip finalisation
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(0)


def pursuit(n, drive, rate, mark, flush, side=1.5, look=0.35, v_max=0.25, k_yaw=1.5):
    """Holonomic pure pursuit on the EKF pose: square path (side) starting at the current pose, heading along the
    path tangent. Runs at `rate` Hz in sim time (the Nav2 controller_frequency is 10 Hz)."""
    e = n.ekf
    x0, y0, w0 = e[1], e[2], e[3]
    c, s = math.cos(w0), math.sin(w0)
    corners = [(0, 0), (side, 0), (side, side), (0, side), (0, 0)]
    pts = []
    for (ax, ay), (bx, by) in zip(corners[:-1], corners[1:]):
        L = math.hypot(bx - ax, by - ay); k = max(int(L / 0.02), 1)
        for i in range(k):
            f = i / k; pts.append((ax + f * (bx - ax), ay + f * (by - ay)))
    pts.append(corners[-1])
    P = [(x0 + c * px - s * py, y0 + s * px + c * py) for px, py in pts]
    mark('path', frame=[x0, y0, w0], side=side, rate=rate)
    idx = 0; dt = 1.0 / rate
    t_start = n.now(); t_next = t_start
    while n.now() - t_start < 60.0:
        if n.now() < t_next:
            time.sleep(0.002); continue
        t_next += dt
        e = n.ekf
        x, y, w = e[1], e[2], e[3]
        best = min(range(idx, min(idx + 40, len(P))), key=lambda i: (P[i][0] - x) ** 2 + (P[i][1] - y) ** 2)
        idx = best
        j = idx; acc = 0.0
        while j + 1 < len(P) and acc < look:
            acc += math.hypot(P[j + 1][0] - P[j][0], P[j + 1][1] - P[j][1]); j += 1
        gx, gy = P[j]
        dist_end = math.hypot(P[-1][0] - x, P[-1][1] - y)
        if idx >= len(P) - 3 or (idx > len(P) * 0.8 and dist_end < 0.03):
            break
        dx, dy = gx - x, gy - y
        d = math.hypot(dx, dy)
        sp = min(v_max, 1.2 * dist_end + 0.05) if idx > len(P) * 0.8 else v_max
        vx_w, vy_w = (sp * dx / d, sp * dy / d) if d > 1e-6 else (0.0, 0.0)
        cw, sw = math.cos(w), math.sin(w)
        vx, vy = cw * vx_w + sw * vy_w, -sw * vx_w + cw * vy_w
        k2 = min(j + 2, len(P) - 1); k1 = max(k2 - 4, 0)
        th = math.atan2(P[k2][1] - P[k1][1], P[k2][0] - P[k1][0]) if k2 > k1 else w
        ew = math.atan2(math.sin(th - w), math.cos(th - w))
        wz = max(-0.8, min(0.8, k_yaw * ew))
        m = Twist(); m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
        n.cmd.publish(m)
        n.add('pp', [round(vx, 4), round(vy, 4), round(wz, 4), idx])
    mark('pursuit_done', idx=idx, n=len(P))
    flush()


if __name__ == '__main__':
    main()
