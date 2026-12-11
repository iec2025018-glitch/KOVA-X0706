"""Live A/B of the driver's common steering gate (11 Dec): spin starts right after an arc and after a crab, where the
modules have to swing up to ~120 deg. Old per-module gating let aligned modules drive while others still swung
(servo fight, +-1.5 N m, motor model capped all wheels ~0.3 s). Runs the same sequence with common_steer_gate
false, then true (switched at runtime), and reports per spin start over the first 1.5 s:
  fight_s    time some wheels are driven (|motor cmd| > 0.5 rad/s) while others are held (< 0.1) with a request
  sat_s      time any wheel joint effort is >= 1.3 N m (fight / saturation)
  capped_s   time the motor model limits a requested wheel to < 50 % of its request
  t80_s      time until the gyro yaw rate reaches 80 % of the command
No gz CLI calls (no keepalive starvation risk): everything is from topics."""
import json, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import JointState, Imu
from rcl_interfaces.srv import SetParameters
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_keepalive import CmdKeepAlive

rclpy.init(); n = Node('spin_gate_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10); ka = CmdKeepAlive(pub)
st, js, gyro = {}, {}, [0.0]
WJ = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint')
n.create_subscription(String, '/motor_model/state', lambda m: st.update(json.loads(m.data)), 10)
n.create_subscription(JointState, '/joint_states', lambda m: js.update({k: (v, e) for k, v, e in zip(m.name, m.velocity, m.effort)}), 10)
n.create_subscription(Imu, '/imu/data', lambda m: gyro.__setitem__(0, m.angular_velocity.z), 50)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 180
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end:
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
    m = dict(fight_s=0.0, sat_s=0.0, capped_s=0.0, t80_s=None, peak_eff=0.0)
    while now() - t0 < sec:
        rclpy.spin_once(n, timeout_sec=0.01)
        t = now(); dt = t - last; last = t
        if not measure or t - t0 > 1.5 or dt <= 0 or dt > 0.1:
            continue
        cmd = st.get('cmd') or [0] * 4; req = st.get('req') or [0] * 4
        drv = [abs(c) > 0.5 for c in cmd]; held = [abs(c) < 0.1 and abs(r) > 0.5 for c, r in zip(cmd, req)]
        if any(drv) and any(held): m['fight_s'] += dt
        eff = [abs(js[j][1]) for j in WJ if j in js]
        if eff:
            m['peak_eff'] = max(m['peak_eff'], max(eff))
            if max(eff) >= 1.3: m['sat_s'] += dt
        if any(abs(r) > 1.0 and abs(c) < 0.5 * abs(r) for c, r in zip(cmd, req)): m['capped_s'] += dt
        if m['t80_s'] is None and wz and gyro[0] * wz >= 0.8 * wz * wz:
            m['t80_s'] = round(t - t0, 3)
    return {k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items()}


rep = {}
for on in (False, True):
    ok = set_gate(on); tag = 'common' if on else 'per_module'
    seg(2.0)
    seg(3.0, vx=0.2, wz=-0.8)                    # arc: modules toe in at mixed angles
    a = seg(3.0, wz=1.0, measure=True)            # spin start straight after the arc
    seg(1.5)
    seg(3.0, vy=0.2)                              # crab: all modules at +90
    b = seg(3.0, wz=-1.0, measure=True)           # spin start from crab: modules swing ~45-135 deg
    seg(2.0)
    rep[tag] = dict(param_set=ok, spin_after_arc=a, spin_after_crab=b)
    print(tag, json.dumps(rep[tag]), flush=True)
print('REPORT ' + json.dumps(rep), flush=True)
ka.set(); time.sleep(0.3)
