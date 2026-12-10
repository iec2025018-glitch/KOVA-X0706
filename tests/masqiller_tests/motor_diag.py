"""Motor-model diagnosis: drive 0.3 m/s from the C1 start (1 m flat, then the 5 deg board) and log the
motor model's per-wheel load / available torque, speeds and the battery current breakdown every 0.5 s."""
import json, math, os, re, subprocess, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import JointState
rclpy.init(); n = Node('motor_diag', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10); st = {}
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_keepalive import CmdKeepAlive
ka = CmdKeepAlive(pub)   # keeps /cmd_vel alive while gx() blocks
n.create_subscription(String, '/motor_model/state', lambda m: st.update(json.loads(m.data)), 10)
js = {}
n.create_subscription(JointState, '/joint_states', lambda m: js.update({k: (v, e) for k, v, e in zip(m.name, m.velocity, m.effort)}), 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
def gx():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True, timeout=20).stdout
    nums = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return nums[-2][0], math.degrees(nums[-1][1])
def run(sec, vx):
    ka.set(vx); t0 = now(); nxt = t0
    while now() - t0 < sec:
        rclpy.spin_once(n, timeout_sec=0.02)
        if now() >= nxt and st:
            nxt += 0.5; x, p = gx()
            print(f"t={now()-t0:4.1f} vx={vx} x={x:6.3f} pitch={p:5.1f} req={st['req']} cmd={st['cmd']} w={st['w_meas']} "
                  f"eff={[round(js[j][1],3) for j in ('front_left_wheel_joint','front_right_wheel_joint','rear_left_wheel_joint','rear_right_wheel_joint') if j in js]} "
                  f"tauL={st['tau_load']} tauA={st['tau_avail']} I={st['i_motor']} loads={st['loads_a']}", flush=True)
run(4.0, 0.0); run(8.0, 0.3); run(2.0, 0.0)
print('DIAG_END')
