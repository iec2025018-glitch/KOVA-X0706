#!/usr/bin/env python3
"""Quick/full tier, validation_courses world: one sim, the robot is teleported between checks (/world/<w>/set_pose).
Run inside ../harness_yos.sh (DOM 100, PART regress_*, sensors:=true motor_model:=true odom_tf:=false).

Order (rest checks first, then the ones that move the robot):
  controllers   6/6 active (controller_manager list_controllers)
  rates         every sensor topic at >= 80 % of its nominal rate in sim time (header stamps)
  odom_gap      joint_state_broadcaster off for 1 s sim (a real joint_states gap), then on: swerve_odometry and every
                other node must survive (the .warn() crash) and /odom must resume
  ekf           /odometry/filtered drift at rest over 20 s sim (EKF from masqiller_navigation localization.launch.py)
  wind          ../wind.py as is (10/20/30 m/s at rest on the mu 1 floor, 20 m/s while driving)
  wrench        proof that the wrench is applied: the same 30 m/s force on the C7 low-mu patch (mu 0.4) must slide the
                robot sideways at (F - mu m g) / m (pose stream from gz-transport, sim time)
  effort_rest   per-wheel effort and the motor model's load at rest on the 5 / 10 deg boards vs m g r sin(a) / 4
  slope         ../slope_test.py as is (SLOPES env: quick 5,10; full 5,10,15,20) for the default motor
  step75        C3 75 mm step, profile C3_std (vx 0.2 for 12 s)
  logs          spawn / world / EKF logs: CustomMeshShape, process has died, Traceback, AttributeError
Env: TAG (harness log tag), WORLD, SLOPES, REGRESS_RUN_DIR (where the EKF log goes)."""
import collections
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rlib import TESTS, count_in_file, emit, guard_env, gz_pose, kill_group_checked, run_script, set_pose  # noqa: E402

guard_env()
signal.signal(signal.SIGALRM, lambda *a: (print('REGRESS ' + json.dumps(dict(id='vc.stage_error', value='watchdog: 2400 s wall')),
                                                flush=True), os._exit(3)))
signal.alarm(2400)

import rclpy  # noqa: E402
from controller_manager_msgs.srv import ListControllers, SwitchController  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image, Imu, JointState, LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

W = os.environ.get('WORLD', 'validation_courses')
TAG = os.environ.get('TAG', '')
LOGS = os.path.join(TESTS, 'logs')
RUN = os.environ.get('REGRESS_RUN_DIR', LOGS)
G, M, R = 9.81, 14.96, 0.040
WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']
SENSORS = {   # topic: (type, nominal Hz in sim time) - URDF <update_rate> of the v2 sensor suite
    '/scan': (LaserScan, 5.5), '/camera/image_raw': (Image, 30.0), '/camera/depth/image_raw': (Image, 30.0),
    '/camera_rear/image_raw': (Image, 15.0), '/imu/data': (Imu, 100.0), '/imu/a/data': (Imu, 200.0),
    '/imu/b/data': (Imu, 200.0), '/imu/c/data': (Imu, 200.0), '/joint_states': (JointState, 100.0)}
for _c in ('fl', 'fr', 'bl', 'br'):
    for _r in ('obstacle', 'cliff'):
        SENSORS[f'/tof/{_c}_{_r}'] = (LaserScan, 30.0)


class N(Node):
    def __init__(s):
        super().__init__('regress_vc', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.lock = threading.Lock()
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.js = None
        s.js_eff = collections.deque(maxlen=4000)
        s.odom = collections.deque(maxlen=4000)
        s.ekf = collections.deque(maxlen=4000)
        s.motor = collections.deque(maxlen=400)
        s.create_subscription(JointState, '/joint_states', s.on_js, 50)
        s.create_subscription(Odometry, '/odom', lambda m: s.odom.append((s.now(), m.pose.pose.position.x, m.pose.pose.position.y)), 50)
        s.create_subscription(Odometry, '/odometry/filtered',
                              lambda m: s.ekf.append((s.now(), m.pose.pose.position.x, m.pose.pose.position.y)), 50)
        s.create_subscription(String, '/motor_model/state', lambda m: s.motor.append((s.now(), json.loads(m.data))), 10)
        s.stamps = None

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def on_js(s, m):
        d = dict(zip(m.name, m.effort)) if len(m.effort) == len(m.name) else {}
        if all(w in d for w in WHEELS):
            s.js_eff.append((s.now(), [d[w] for w in WHEELS]))

    def count(s, topic, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with s.lock:
            if s.stamps is not None:
                s.stamps[topic].add(round(st, 6))


from gz.msgs.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport import Node as GzNode  # noqa: E402
TRACE = collections.deque(maxlen=50000)          # (t_sim, x, y, z, qx, qy, qz, qw) of the model, gz dynamic_pose stream


def _on_pose(msg):
    for p in msg.pose:
        if p.name == 'masqiller':
            TRACE.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, p.position.x, p.position.y, p.position.z,
                          p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))


GZN = GzNode()
GZN.subscribe(Pose_V, f'/world/{W}/dynamic_pose/info', _on_pose)


def stream_pose():
    """Latest [x, y, z, roll, pitch, yaw] from the pose stream: non-blocking, so /cmd_vel never pauses (the driver
    stops after 0.5 s without /cmd_vel; `gz model -p` takes ~0.5 s wall on a loaded machine)."""
    if not TRACE:
        return None
    t, x, y, z, qx, qy, qz, qw = TRACE[-1]
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return [x, y, z, roll, pitch, yaw]


rclpy.init()
n = N()
ex = MultiThreadedExecutor(num_threads=4)
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()


def sim_sleep(dt, vx=0.0, vy=0.0, wz=0.0, every=None, fn=None):
    t0 = n.now()
    last = -1e9
    while n.now() - t0 < dt:
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        n.cmd.publish(m)
        if fn and n.now() - last >= every:
            last = n.now()
            fn()
        time.sleep(0.02)


def call(cli, req, timeout=30.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def stage(name, fn):
    t0 = time.time()
    try:
        fn()
    except Exception as e:  # noqa: BLE001  one broken stage must not hide the others
        import traceback
        traceback.print_exc()
        emit(f'vc.{name}.stage_error', f'{type(e).__name__}: {e}', 'stage raised')
    print(f'stage {name}: {time.time() - t0:.0f} s wall, sim t {n.now():.1f}', flush=True)


# ------------------------------------------------------------------------------------------------------------------
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or n.now() < 1) and time.time() < end:
    time.sleep(0.1)
t_start = time.time()
s_start = n.now()
ekf_proc = None


def controllers():
    cli = n.create_client(ListControllers, '/controller_manager/list_controllers')
    r = call(cli, ListControllers.Request())
    act = sorted(c.name for c in r.controller if c.state == 'active') if r else []
    emit('vc.controllers_active', len(act) if r else None, ', '.join(act) or 'list_controllers failed')


def start_ekf():
    global ekf_proc
    log = open(os.path.join(RUN, 'ekf_localization.log'), 'w')
    ekf_proc = subprocess.Popen(['ros2', 'launch', 'masqiller_navigation', 'localization.launch.py', 'sim:=true',
                                 'scan:=false', 'tof:=false'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def rates():
    subs = [n.create_subscription(t, tp, lambda m, tp=tp: n.count(tp, m), qos_profile_sensor_data)
            for tp, (t, hz) in SENSORS.items()]
    sim_sleep(2.0)                                              # discovery + first frames
    with n.lock:
        n.stamps = collections.defaultdict(set)
    w0, t0 = time.time(), n.now()
    sim_sleep(10.0)
    t1 = n.now()
    with n.lock:
        st, n.stamps = n.stamps, None
    for s in subs:
        n.destroy_subscription(s)
    win = t1 - t0
    for tp, (t, hz) in SENSORS.items():
        k = sum(1 for x in st.get(tp, ()) if t0 - 0.05 <= x <= t1 + 0.05)
        emit(f'vc.rate{tp.replace("/", ".")}', k / win / hz, f'{k} stamps in {win:.1f} s sim = {k / win:.1f} Hz, nominal {hz} Hz')
    emit('vc.rtf_at_rest_with_sensors', win / (time.time() - w0), 'sim s / wall s during the rate window (info)')


def odom_gap():
    before = set(n.get_node_names())
    cli = n.create_client(SwitchController, '/controller_manager/switch_controller')
    spawn_log = os.path.join(LOGS, f'spawn_{TAG}.log')
    gaps0 = count_in_file(spawn_log, [r'joint_states gap'])[r'joint_states gap'] or 0
    req = SwitchController.Request()
    req.deactivate_controllers = ['joint_state_broadcaster']
    req.strictness = 2
    req.timeout.sec = 10
    r1 = call(cli, req)
    t_off = n.now()
    sim_sleep(1.0)
    req = SwitchController.Request()
    req.activate_controllers = ['joint_state_broadcaster']
    req.strictness = 2
    req.timeout.sec = 10
    r2 = call(cli, req)
    t_on = n.now()
    sim_sleep(3.0)
    resumed = [t for t, x, y in list(n.odom) if t > t_on + 0.2]
    after = set(n.get_node_names())
    lost = sorted(before - after)
    gaps1 = count_in_file(spawn_log, [r'joint_states gap'])[r'joint_states gap'] or 0
    emit('vc.odom_gap.switch_ok', bool(r1 and r1.ok and r2 and r2.ok), f'deactivate {r1 and r1.ok}, activate {r2 and r2.ok}, '
         f'gap {t_on - t_off:.2f} s sim')
    emit('vc.odom_gap.odom_resumed', len(resumed) > 10, f'{len(resumed)} /odom msgs in the 2.8 s after the gap')
    emit('vc.odom_gap.nodes_lost', len(lost), ', '.join(lost) or f'all {len(before)} nodes alive')
    emit('vc.odom_gap.gap_warning_logged', gaps1 > gaps0, f'"joint_states gap" lines in the spawn log {gaps0} -> {gaps1}')


def ekf():
    end = time.time() + 120
    while not n.ekf and time.time() < end:
        sim_sleep(0.5)
    if not n.ekf:
        emit('vc.ekf.drift_20s_m', None, 'no /odometry/filtered within 120 s wall')
        return
    sim_sleep(3.0)
    e0, o0 = n.ekf[-1], n.odom[-1] if n.odom else None
    sim_sleep(20.0)
    e1, o1 = n.ekf[-1], n.odom[-1] if n.odom else None
    emit('vc.ekf.drift_20s_m', math.hypot(e1[1] - e0[1], e1[2] - e0[2]), f'/odometry/filtered over {e1[0] - e0[0]:.1f} s sim at rest', 'm')
    if o0 and o1:
        emit('vc.ekf.wheel_odom_drift_20s_m', math.hypot(o1[1] - o0[1], o1[2] - o0[2]), '/odom over the same window', 'm')


def wind():
    set_pose(W, 0.0, 0.0, 0.12)
    sim_sleep(3.0)
    rc, txt, rep = run_script([sys.executable, os.path.join(TESTS, 'wind.py')], env=dict(WORLD=W), timeout=900)
    if not rep:
        emit('vc.wind.rest_30ms.drift_mm', None, f'wind.py rc {rc}: {txt[-200:]}')
        return
    for v in ('10', '20', '30'):
        r = rep[f'rest_{v}ms']
        emit(f'vc.wind.rest_{v}ms.drift_mm', r['drift_mm'], f"{r['force_N']} N side force at rest, mu 1 floor", 'mm')
        emit(f'vc.wind.rest_{v}ms.max_roll_deg', r['max_roll_deg'], '', 'deg')
    d = rep['drive_0.3_wind_20ms']
    emit('vc.wind.drive_20ms.side_drift_mm', d['side_drift_mm'], f"{d['force_N']} N while driving 0.3 m/s for 4 s", 'mm')
    emit('vc.wind.drive_20ms.heading_change_deg', d['heading_change_deg'], '', 'deg')
    emit('vc.wind.drive_20ms.forward_m', d['forward_m'], 'distance in 4 s at 0.3 m/s (motor model on)', 'm', tol=0.08)


def wrench():
    """The same EntityWrench as wind.py on the C7 low-mu patch: 83.2 N > mu m g = 58.7 N, so it must slide."""
    F, MU = 83.2, 0.4
    trace = TRACE
    y_start = -25.25                                     # patch y -25.6 .. -24.4; +y push has 0.6 m to its edge
    set_pose(W, 2.0, y_start, 0.121)
    sim_sleep(3.0)
    end = time.time() + 30
    while not trace and time.time() < end:
        time.sleep(0.2)
    if not trace:
        emit('vc.wrench.lowmu_disp_mm', None, 'no gz dynamic_pose stream')
        return
    t0, x0, y0, z0 = trace[-1][:4]
    topic = f'/world/{W}/wrench'
    ent = 'entity {name: "masqiller::base_footprint" type: LINK}'
    subprocess.run(['gz', 'topic', '-t', topic + '/persistent', '-m', 'gz.msgs.EntityWrench', '-p',
                    f'{ent} wrench {{force {{y: {F}}}}}'], timeout=20)
    t_cmd = trace[-1][0]
    moved = None
    end = time.time() + 60
    while time.time() < end:                                  # 0.4 s sim of push after the motion starts
        time.sleep(0.01)
        if moved is None:
            moved = next((r[0] for r in list(trace) if r[0] > t_cmd - 0.5 and r[2] - y0 > 0.001), None)
        elif trace[-1][0] - moved >= 0.4:
            break
    subprocess.run(['gz', 'topic', '-t', topic + '/clear', '-m', 'gz.msgs.Entity', '-p',
                    'name: "masqiller::base_footprint" type: LINK'], timeout=20)
    t_clear = trace[-1][0]
    sim_sleep(2.0)
    t1, x1, y1, z1 = trace[-1][:4]
    disp = (y1 - y0) * 1e3
    emit('vc.wrench.lowmu_disp_mm', disp, f'side displacement under {F} N on mu {MU}; push ~{t_clear - (moved or t_clear):.2f} s sim', 'mm')
    acc = None
    if moved is not None:
        # acceleration from a quadratic fit of y(t) over the first 0.3 s of the slide
        import numpy as np
        seg = [(r[0] - moved, r[2]) for r in list(trace) if moved <= r[0] <= min(moved + 0.3, t_clear)]
        if len(seg) >= 8:
            tt, yy = np.array(seg).T
            acc = 2 * np.polyfit(tt, yy, 2)[0]
    exp = (F - MU * M * G) / M
    emit('vc.wrench.lowmu_accel_mps2', acc, f'quadratic fit of y(t); hand (F - mu m g) / m = {exp:.2f} m/s^2', 'm/s^2')
    set_pose(W, 0.0, 0.0, 0.12)
    sim_sleep(2.0)


def effort_rest():
    Y = {5: 2.5, 10: 5.0}
    for a, y in Y.items():
        th = math.radians(a)
        s_on = 0.6                                           # robot centre 0.6 m up the 1.22 m board
        set_pose(W, 1.0 + s_on * math.cos(th), y, s_on * math.sin(th) + 0.03, pitch=-th)
        sim_sleep(4.0)
        t0 = n.now()
        sim_sleep(2.0)
        eff = [sum(e) / 4.0 for t, e in list(n.js_eff) if t >= t0]
        mot = [sum(d['tau_load']) / 4.0 for t, d in list(n.motor) if t >= t0 and 'tau_load' in d]
        p = gz_pose()
        hand = M * G * R / 4 * math.sin(th)
        emit(f'vc.effort_rest.{a}deg.joint_effort_nm', abs(sum(eff) / len(eff)) if eff else None,
             f'mean of the 4 wheel efforts over 2 s ({len(eff)} msgs); hand m g r sin(a) / 4 = {hand:.4f}', 'N m')
        emit(f'vc.effort_rest.{a}deg.motor_tau_load_nm', abs(sum(mot) / len(mot)) if mot else None,
             f'/motor_model/state tau_load mean ({len(mot)} msgs)', 'N m')
        emit(f'vc.effort_rest.{a}deg.pitch_deg', abs(math.degrees(p[4])) if p else None, 'robot on the board', 'deg')
    set_pose(W, 0.0, 0.0, 0.12)
    sim_sleep(2.0)


def slope():
    slopes = os.environ.get('SLOPES', '5,10')
    rc, txt, rep = run_script([sys.executable, os.path.join(TESTS, 'slope_test.py')], env=dict(SLOPES=slopes, CASE='regress'),
                              timeout=1500)
    if not rep:
        emit('vc.slope.5.outcome', None, f'slope_test.py rc {rc}: {txt[-200:]}')
        return
    for a, r in rep['slopes'].items():
        tier = 'quick' if a in ('5', '10') else 'full'
        emit(f'vc.slope.{a}.outcome', r['outcome'], f"v_end {r['v_end_mps']} m/s, progress {r['progress_m']} m", tier=tier)
        emit(f'vc.slope.{a}.progress_m', r['progress_m'], 'distance up the board at the hold', 'm', tol=0.06, tier=tier)
        emit(f'vc.slope.{a}.v_end_mps', r['v_end_mps'], 'climb speed over the last 2 s', 'm/s', tol=0.04, tier=tier)
        emit(f'vc.slope.{a}.max_pitch_deg', r['max_pitch_deg'], '', 'deg', tol=1.5, tier=tier)
        emit(f'vc.slope.{a}.mean_batt_a', r['mean_batt_a'], 'mean battery current while driving (info)', 'A', tol=1.0, tier=tier)


def step75():
    set_pose(W, 0.0, -10.0, 0.12)
    sim_sleep(3.0)
    log = []
    sim_sleep(12.0, vx=0.2, every=0.5, fn=lambda: log.append((n.now(), stream_pose())))
    sim_sleep(2.0)
    log = [(t, p) for t, p in log if p]
    xe = log[-1][1][0] if log else None
    mp = max(abs(math.degrees(p[4])) for t, p in log) if log else None
    mr = max(abs(math.degrees(p[3])) for t, p in log) if log else None
    # stall: no forward progress (< 5 mm) over the last 3 s while still commanded
    last3 = [p[0] for t, p in log if t >= log[-1][0] - 3.0] if log else []
    outcome = None
    if log:
        outcome = 'success' if xe > 2.2 else ('stall' if last3 and max(last3) - min(last3) < 0.005 else 'moving')
    emit('vc.step75.outcome', outcome, f'C3_std vx 0.2 for 12 s; x_end {xe}')
    emit('vc.step75.x_end_m', xe, 'robot centre x at the end (up-edge at x = 1.00)', 'm')
    emit('vc.step75.max_pitch_deg', mp, '', 'deg', tol=2.0)
    emit('vc.step75.max_roll_deg', mr, '', 'deg', tol=2.0)
    sim_sleep(3.0, vx=-0.2)


def logs():
    pats = [r'CustomMeshShape', r'process has died', r'Traceback', r'AttributeError']
    sp = count_in_file(os.path.join(LOGS, f'spawn_{TAG}.log'), pats)
    wd = count_in_file(os.path.join(LOGS, f'world_{TAG}.log'), pats)
    ek = count_in_file(os.path.join(RUN, 'ekf_localization.log'), pats)
    emit('vc.log.world_custommeshshape', wd[pats[0]], 'world log "CustomMeshShape ... submesh will be ignored"')
    emit('vc.log.process_died', (sp[pats[1]] or 0) + (wd[pats[1]] or 0) + (ek[pats[1]] or 0), 'spawn + world + EKF logs, before shutdown')
    emit('vc.log.traceback', (sp[pats[2]] or 0) + (ek[pats[2]] or 0), 'spawn + EKF logs, before shutdown')
    emit('vc.log.attributeerror', (sp[pats[3]] or 0) + (ek[pats[3]] or 0), 'spawn + EKF logs (the .warn() crash)')


try:
    stage('controllers', controllers)
    start_ekf()
    stage('rates', rates)
    stage('odom_gap', odom_gap)
    stage('ekf', ekf)
    stage('wind', wind)
    stage('wrench', wrench)
    stage('effort_rest', effort_rest)
    stage('slope', slope)
    stage('step75', step75)
    stage('logs', logs)
    emit('vc.sim_s', n.now() - s_start, 'sim time used by the checks (info)', 's')
    emit('vc.rtf_mean', (n.now() - s_start) / (time.time() - t_start), 'mean RTF over all checks (info)')
finally:
    if ekf_proc:
        kill_group_checked(ekf_proc.pid)
    ex.shutdown()
os._exit(0)
