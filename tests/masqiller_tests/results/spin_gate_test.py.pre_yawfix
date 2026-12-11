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
os._exit after the REPORT is flushed (gz/rclpy exit segfault, rc 139); exit 1 on an exception."""
import json, math, os, sys, time, traceback
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import JointState, Imu
from rcl_interfaces.srv import SetParameters
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_keepalive import CmdKeepAlive

WINDOW = float(os.environ.get('WINDOW', '5.0'))
rclpy.init(); n = Node('spin_gate_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10); ka = CmdKeepAlive(pub)
st, js, gyro = {}, {}, [0.0]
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
n.create_subscription(Imu, '/imu/data', lambda m: gyro.__setitem__(0, m.angular_velocity.z), 50)
now = lambda: n.get_clock().now().nanoseconds * 1e-9  # noqa: E731
end = time.time() + 180
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1 or not st) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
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
    m = dict(fight_s=0.0, t80_s=None, yaw_2s=None, yaw_3s=None, yaw_end=0.0, gz_wheel_eff_peak=0.0)
    steer = []                                    # (t, [steer positions])
    yaw = 0.0
    if measure:
        REC['ms'] = []; REC['on'] = True
    while now() - t0 < sec:
        rclpy.spin_once(n, timeout_sec=0.01)
        t = now(); dt = t - last; last = t
        if not measure or dt <= 0 or dt > 0.1:
            continue
        tr = t - t0
        yaw += gyro[0] * dt
        if m['yaw_2s'] is None and tr >= 2.0: m['yaw_2s'] = round(math.degrees(yaw), 1)
        if m['yaw_3s'] is None and tr >= 3.0: m['yaw_3s'] = round(math.degrees(yaw), 1)
        cmd = st.get('cmd') or [0.0] * 4
        swinging = any(abs(js[j][1]) > 0.3 for j in SJ if j in js)
        if any(abs(c) > 0.5 for c in cmd) and swinging: m['fight_s'] += dt
        if all(j in js for j in SJ): steer.append((tr, [js[j][0] for j in SJ]))
        eff = [abs(js[j][2]) for j in WJ if j in js and js[j][2] == js[j][2]]
        if eff: m['gz_wheel_eff_peak'] = max(m['gz_wheel_eff_peak'], max(eff))
        if m['t80_s'] is None and wz and gyro[0] * wz >= 0.8 * wz * wz:
            m['t80_s'] = round(tr, 3)
    REC['on'] = False
    if not measure:
        return None
    m['yaw_end'] = round(math.degrees(yaw), 1); m['yaw_cmd_end'] = round(math.degrees(wz * sec), 1)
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
                        and all(rep[t][c]['ms_samples'] >= 10 and not rep[t][c]['bms_cut']
                                for t in ('common', 'per_module') for c in ('spin_after_arc', 'spin_after_crab')))
    print('REPORT ' + json.dumps(rep), flush=True)
    code = 0
except Exception:
    traceback.print_exc(); code = 1
ka.set(); time.sleep(0.3)
sys.stdout.flush(); sys.stderr.flush()
os._exit(code)   # no interpreter teardown: gz/rclpy exit segfault (rc 139) after the data was complete
