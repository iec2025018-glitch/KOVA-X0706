"""Live A/B of the driver's common steering gate (11 Dec): spin starts right after an arc and after a crab, where the
modules have to swing up to ~120 deg. Old per-module gating let aligned modules drive while others still swung
(wheel-steer fight; the motor model then capped all wheels ~0.3 s). Runs the same sequence with common_steer_gate
false, then true (switched at runtime), and reports per spin start over a WINDOW (5 s) window.

spin_gate3 (11 Dec) metric redesign; spin_gate2 was inconclusive: fight_s 0 in both modes (it required a held wheel
with a request > 0.5 rad/s, but the per-module gate zeroes the REQUEST of a swinging module, so it could never fire),
t80 never reached (1.5 s window < the ~2.2 s gz steering settle) and sat_s / peak_eff read the gz wheel servo's
1.6 N m effort cap, not the motor (stall 0.107 N m at the wheel). Now, all from the motor model (/motor_model/state)
plus joint states, never the wheel joint effort as a torque:
  fight_s      time a wheel is DRIVEN by the motor model (|cmd| > 0.5 rad/s) while some module is still SWINGING
               (|steer joint velocity| > 0.3 rad/s): what the common gate is meant to remove
  align_s      time until every steer joint is within 0.05 rad of its end-of-window angle (steering settle)
  servo_as / servo_a_peak   motor-model steering-servo current (loads_a.servos: stall-weighted by the servo load)
                            integral (A s) / peak: the steer side of the fight
  wheel_as / i_motor_peak   motor-model wheel current integral (A s, loads_a.wheels) / peak |i_motor| per wheel
  batt_as      pack charge drawn in the window (A s, i_batt)
  capped_s     time the motor model holds a requested wheel (> 1 rad/s) under 50 % of its request
  limited_s    time any motor is torque/current limited (motor-model 'limited' flags)
  t80_s        time until the gyro yaw rate reaches 80 % of the command; yaw_2s / yaw_3s / yaw_end: yaw turned (deg)
               vs the command (wz * t), i.e. how much rotation the gate delays or the fight costs
  gz_wheel_eff_peak  peak gz wheel joint effort, for reference only (the sim servo's cap, not motor torque)
os._exit after the REPORT is flushed (gz/rclpy exit segfault, rc 139); exit 1 on an exception.

yawfix (11 Dec, after spin_gate3 / spin_gate_b3 reported yaw_2s / yaw_3s / yaw_end exactly 0.0 and t80 null in EVERY
case): the yaw came only from the /imu/data gyro, which never delivered a message in those runs:
  - spin_gate.sh runs sensors:=false, and spawn_masqiller.launch.py fix_urdf() drops every <sensor> then (the spawn
    log says "no IMU in the URDF"): nothing is ever published on /imu/data, gyro[0] stayed at its 0.0 default;
  - since imu_cov_fill.py (16:43) republishes /imu/data BEST_EFFORT and this node subscribed RELIABLE: "offering
    incompatible QoS" warning in spin_gate_b3.txt, so even with sensors on nothing would arrive.
Now the yaw is the Gazebo ground truth (gz-transport /world/<WORLD>/pose/info, model MODEL, sim-time stamped,
unwrapped), independent of sensors:=; yaw rate for t80 = its slope over >= RATE_WIN sim s. The gyro is kept as a
cross-check (sensor-data QoS, yaw_end_gyro, None when no gyro message arrived). No ground-truth sample in a window ->
yaw fields None (never a fake 0.0), a warning, and valid false.
  yaw_src / gt_samples / gyro_samples   where the yaw came from and how many samples the window had
  yaw_rate_peak   peak |ground-truth yaw rate| in the window (rad/s), signed like the command"""
import json, math, os, sys, threading, time, traceback
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import JointState, Imu
from rcl_interfaces.srv import SetParameters
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_keepalive import CmdKeepAlive

WINDOW = float(os.environ.get('WINDOW', '5.0'))
WORLD = os.environ.get('WORLD', 'masqiller_test'); MODEL = os.environ.get('MODEL', 'masqiller')
RATE_WIN = 0.1                                    # sim s: ground-truth yaw-rate differencing window
GT = {'n': 0, 't': None, 'raw': None, 'yaw_u': 0.0, 'rate': 0.0, 'hist': deque()}
GT_LOCK = threading.Lock()


def on_gt(msg):
    """gz-transport thread: ground-truth yaw of MODEL, unwrapped, and its rate over >= RATE_WIN sim s."""
    for p in msg.pose:
        if p.name != MODEL:
            continue
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with GT_LOCK:
            if GT['t'] is not None and t <= GT['t']:
                return                            # repeated / out-of-order stamp
            if GT['raw'] is not None:
                d = yaw - GT['raw']
                GT['yaw_u'] += math.atan2(math.sin(d), math.cos(d))
            GT['raw'] = yaw; GT['t'] = t; GT['n'] += 1
            h = GT['hist']; h.append((t, GT['yaw_u']))
            while len(h) > 2 and t - h[1][0] >= RATE_WIN:
                h.popleft()
            if t - h[0][0] >= 0.5 * RATE_WIN:
                GT['rate'] = (GT['yaw_u'] - h[0][1]) / (t - h[0][0])
        return


def gt_snap():
    with GT_LOCK:
        return dict(n=GT['n'], t=GT['t'], yaw_u=GT['yaw_u'], rate=GT['rate'])


gzn = GzNode()
GT_SUB_OK = gzn.subscribe(Pose_V, f'/world/{WORLD}/pose/info', on_gt)
rclpy.init(); n = Node('spin_gate_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10); ka = CmdKeepAlive(pub)
st, js, gyro = {}, {}, [0.0, 0]                 # gyro: [latest z rate, message count]
REC = {'on': False, 'ms': []}                     # motor-model states received while a window is measured
WJ = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint')
SJ = ('front_left_steer_joint', 'front_right_steer_joint', 'rear_left_steer_joint', 'rear_right_steer_joint')


def on_ms(m):
    try:
        d = json.loads(m.data)
    except ValueError:
        return
    st.clear(); st.update(d)
    if REC['on']:
        REC['ms'].append(d)


def on_js(m):
    for i, k in enumerate(m.name):
        js[k] = (m.position[i] if i < len(m.position) else float('nan'), m.velocity[i] if i < len(m.velocity) else 0.0,
                 m.effort[i] if i < len(m.effort) else float('nan'))


n.create_subscription(String, '/motor_model/state', on_ms, 10)
n.create_subscription(JointState, '/joint_states', on_js, 20)


def on_imu(m):
    gyro[0] = m.angular_velocity.z; gyro[1] += 1


# sensor-data QoS (BEST_EFFORT) matches both a RELIABLE (bridge) and a BEST_EFFORT (imu_cov_fill.py) publisher
n.create_subscription(Imu, '/imu/data', on_imu, qos_profile_sensor_data)
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731
end = time.time() + 180
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1 or not st or not gt_snap()['n']) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
if not gt_snap()['n']:
    n.get_logger().warning(f'no ground-truth pose for model {MODEL} on /world/{WORLD}/pose/info (subscribe ok '
                           f'{GT_SUB_OK}): yaw metrics will be None and the report invalid')
if not gyro[1]:
    n.get_logger().warning('no /imu/data message yet (sensors:=false drops the IMU): yaw_end_gyro will be None')
cli = n.create_client(SetParameters, '/swerve_driver/set_parameters')
cli.wait_for_service(timeout_sec=30)


def set_gate(on):
    req = SetParameters.Request(); req.parameters = [Parameter('common_steer_gate', value=on).to_parameter_msg()]
    f = cli.call_async(req); t = time.time()
    while not f.done() and time.time() - t < 10:
        rclpy.spin_once(n, timeout_sec=0.05)
    return f.done() and all(r.successful for r in f.result().results)


def seg(sec, vx=0.0, vy=0.0, wz=0.0, measure=False):
    ka.set(vx, vy, wz); t0 = now(); last = t0
    m = dict(fight_s=0.0, t80_s=None, yaw_2s=None, yaw_3s=None, yaw_end=None, gz_wheel_eff_peak=0.0)
    steer = []                                    # (t, [steer positions])
    yaw = 0.0                                     # gyro-integrated yaw (cross-check only)
    g0 = gt_snap(); gyro_n0 = gyro[1]; yaw_gt = None; rate_pk = 0.0
    if measure:
        REC['ms'] = []; REC['on'] = True
    while now() - t0 < sec:
        rclpy.spin_once(n, timeout_sec=0.01)
        t = now(); dt = t - last; last = t
        if not measure or dt <= 0 or dt > 0.1:
            continue
        tr = t - t0
        if gyro[1] > gyro_n0: yaw += gyro[0] * dt
        g = gt_snap()
        if g['n']:
            if not g0['n']: g0 = g                # first ground-truth sample arrived inside the window
            yaw_gt = g['yaw_u'] - g0['yaw_u']
            if g['n'] > g0['n'] and abs(g['rate']) > abs(rate_pk): rate_pk = g['rate']
        if yaw_gt is not None:
            if m['yaw_2s'] is None and tr >= 2.0: m['yaw_2s'] = round(math.degrees(yaw_gt), 1)
            if m['yaw_3s'] is None and tr >= 3.0: m['yaw_3s'] = round(math.degrees(yaw_gt), 1)
        cmd = st.get('cmd') or [0.0] * 4
        swinging = any(abs(js[j][1]) > 0.3 for j in SJ if j in js)
        if any(abs(c) > 0.5 for c in cmd) and swinging: m['fight_s'] += dt
        if all(j in js for j in SJ): steer.append((tr, [js[j][0] for j in SJ]))
        eff = [abs(js[j][2]) for j in WJ if j in js and js[j][2] == js[j][2]]
        if eff: m['gz_wheel_eff_peak'] = max(m['gz_wheel_eff_peak'], max(eff))
        if m['t80_s'] is None and wz and g['n'] > g0['n'] and g['rate'] * wz >= 0.8 * wz * wz:
            m['t80_s'] = round(tr, 3)
    REC['on'] = False
    if not measure:
        return None
    g = gt_snap()
    m['gt_samples'] = g['n'] - g0['n'] if g0['n'] else g['n']
    m['gyro_samples'] = gyro[1] - gyro_n0
    m['yaw_src'] = 'gz_pose' if m['gt_samples'] else None
    m['yaw_end'] = None if yaw_gt is None else round(math.degrees(yaw_gt), 1)
    m['yaw_end_gyro'] = round(math.degrees(yaw), 1) if m['gyro_samples'] else None
    m['yaw_rate_peak'] = round(rate_pk, 3) if m['gt_samples'] else None
    m['yaw_cmd_end'] = round(math.degrees(wz * sec), 1)
    if not m['gt_samples']:
        n.get_logger().warning(f'no ground-truth pose in this {sec:.1f} s window: yaw metrics None')
    # steering settle: every steer joint within 0.05 rad of its end-of-window angle from then on
    m['align_s'] = None
    if steer:
        fin = steer[-1][1]; ok_from = None
        for t, p in steer:
            if all(abs(a - b) < 0.05 for a, b in zip(p, fin)):
                ok_from = t if ok_from is None else ok_from
            else:
                ok_from = None
        m['align_s'] = None if ok_from is None else round(ok_from, 3)
    # motor-model integrals over the window (state at diag rate; dt from its own sim time t)
    ms = REC['ms']
    sv = dict(servo_as=0.0, wheel_as=0.0, batt_as=0.0, capped_s=0.0, limited_s=0.0)
    pk = dict(servo_a_peak=0.0, i_motor_peak=0.0, i_batt_peak=0.0)
    for a, b in zip(ms, ms[1:]):
        dt = (b.get('t') or 0.0) - (a.get('t') or 0.0)
        if dt <= 0 or dt > 0.5:
            continue
        la = b.get('loads_a') or {}
        sv['servo_as'] += dt * la.get('servos', 0.0); sv['wheel_as'] += dt * la.get('wheels', 0.0)
        sv['batt_as'] += dt * (b.get('i_batt') or 0.0)
        cmd, req = b.get('cmd') or [0] * 4, b.get('req') or [0] * 4
        if any(abs(r) > 1.0 and abs(c) < 0.5 * abs(r) for c, r in zip(cmd, req)): sv['capped_s'] += dt
        if any(b.get('limited') or []): sv['limited_s'] += dt
    for b in ms:
        la = b.get('loads_a') or {}
        pk['servo_a_peak'] = max(pk['servo_a_peak'], la.get('servos', 0.0))
        pk['i_motor_peak'] = max([pk['i_motor_peak']] + [abs(v) for v in (b.get('i_motor') or [])])
        pk['i_batt_peak'] = max(pk['i_batt_peak'], b.get('i_batt') or 0.0)
    m.update(sv); m.update(pk); m['ms_samples'] = len(ms); m['window_s'] = sec
    m['bms_cut'] = any(b.get('bms_cut') for b in ms)
    return {k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items()}


try:
    rep = {'window_s': WINDOW, 'variant': st.get('variant'), 'driver': st.get('driver')}
    for on in (False, True):
        ok = set_gate(on); tag = 'common' if on else 'per_module'
        seg(2.0)
        seg(3.0, vx=0.2, wz=-0.8)                    # arc: modules toe in at mixed angles
        a = seg(WINDOW, wz=1.0, measure=True)         # spin start straight after the arc
        seg(1.5)
        seg(3.0, vy=0.2)                              # crab: all modules at +90
        b = seg(WINDOW, wz=-1.0, measure=True)        # spin start from crab: modules swing ~45-135 deg
        seg(2.0)
        rep[tag] = dict(param_set=ok, spin_after_arc=a, spin_after_crab=b)
        print(tag, json.dumps(rep[tag]), flush=True)
    # A/B: common - per_module for the key metrics
    keys = ('fight_s', 'align_s', 't80_s', 'yaw_2s', 'yaw_3s', 'yaw_end', 'servo_as', 'wheel_as', 'batt_as', 'capped_s',
            'limited_s', 'i_motor_peak')
    rep['delta_common_minus_per_module'] = {
        case: {k: (None if rep['common'][case].get(k) is None or rep['per_module'][case].get(k) is None
                   else round(rep['common'][case][k] - rep['per_module'][case][k], 3)) for k in keys}
        for case in ('spin_after_arc', 'spin_after_crab')}
    rep['valid'] = bool(all(rep[t]['param_set'] for t in ('common', 'per_module'))
                        and all(rep[t][c]['ms_samples'] >= 10 and not rep[t][c]['bms_cut'] and rep[t][c]['gt_samples'] >= 10
                                for t in ('common', 'per_module') for c in ('spin_after_arc', 'spin_after_crab')))
    print('REPORT ' + json.dumps(rep), flush=True)
    code = 0
except Exception:
    traceback.print_exc(); code = 1
ka.set(); time.sleep(0.3)
sys.stdout.flush(); sys.stderr.flush()
os._exit(code)   # no interpreter teardown: gz/rclpy exit segfault (rc 139) after the data was complete
