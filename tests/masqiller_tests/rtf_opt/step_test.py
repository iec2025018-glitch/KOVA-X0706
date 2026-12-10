#!/usr/bin/env python3
"""Accuracy check for RTF changes: step / low-mu scenarios of slip_test.py on validation_courses, without the EKF.
Each scenario: teleport, settle, drive the segments (sim time), stop; samples the gz model pose every 0.25 sim-s.
Reports per scenario: final x/y/z and yaw, progress along x, max z rise, max |pitch|, and the rate of
/joint_states, /odom, /wheel_controller/commands per sim-s (do the async nodes keep up when RTF is uncapped?).
Run inside harness_rtf.sh (WORLD=validation_courses). Env SCEN (comma list), CASE."""
import json, math, os, re, subprocess, time
import sys
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests'))
from cmd_keepalive import CmdKeepAlive  # noqa: E402  /cmd_vel from a 50 Hz wall thread (pose reads block ~0.5 s)
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

W = os.environ.get('WORLD', 'validation_courses')
SCEN = {   # (x, y, z, yaw), settle s, segments [(dur, vx, vy, wz)]   (from slip/slip_test.py)
    'flat': ((0.0, 0.0, 0.12, 0.0), 3.0, [(6, 0.3, 0, 0), (1.5, 0, 0, 0), (4, 0, -0.2, 0), (1.5, 0, 0, 0), (4, 0, 0, 0.6),
                                          (1.5, 0, 0, 0), (5, 0.2, 0, 0.3), (2, 0, 0, 0)]),
    'step_60': ((0.0, -7.5, 0.12, 0.0), 3.0, [(10, 0.2, 0, 0), (2, 0, 0, 0)]),
    'step_75': ((0.0, -10.0, 0.12, 0.0), 3.0, [(10, 0.2, 0, 0), (2, 0, 0, 0)]),
    'low_mu': ((0.0, -25.0, 0.12, 0.0), 3.0, [(12, 0.3, 0, 0), (2, 0, 0, 0)]),
}
rclpy.init()
n = Node('step_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)
ka = CmdKeepAlive(pub)
cnt = {'/joint_states': 0, '/odom': 0, '/wheel_controller/commands': 0}
def cb(k):
    def f(_m):
        cnt[k] += 1
    return f
n.create_subscription(JointState, '/joint_states', cb('/joint_states'), 50)
n.create_subscription(Odometry, '/odom', cb('/odom'), 50)
n.create_subscription(Float64MultiArray, '/wheel_controller/commands', cb('/wheel_controller/commands'), 50)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)


def pose():
    out = subprocess.run(['gz', 'model', '-m', 'masqiller', '-p'], capture_output=True, text=True).stdout
    rows = [list(map(float, l.strip(' []').split())) for l in out.splitlines() if re.match(r'\s*\[[-\d.e ]+\]\s*$', l)]
    return rows[-2] + rows[-1] if len(rows) >= 2 else None


def hold(s, vx=0.0, vy=0.0, wz=0.0, log=None):
    ka.set(vx, vy, wz)          # the keep-alive thread publishes; pose() below may block ~0.5 s wall
    t0 = now(); last = -1.0
    while now() - t0 < s:
        rclpy.spin_once(n, timeout_sec=0.01)
        if log is not None and now() - last >= 0.25:
            last = now(); p = pose()
            if p:
                log.append(p)


rep = {}
for name in os.environ.get('SCEN', 'flat,step_60,step_75,low_mu').split(','):
    (x, y, z, yaw), settle, segs = SCEN[name]
    q = f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'
    subprocess.run(['gz', 'service', '-s', f'/world/{W}/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '3000', '--req', q], capture_output=True)
    hold(settle)
    p0 = pose(); log = []
    c0 = dict(cnt); s0 = now(); w0 = time.time()
    for d, vx, vy, wz in segs:
        hold(d, vx, vy, wz, log)
    p1 = pose(); s1 = now(); w1 = time.time()
    hz = {k: round((cnt[k] - c0[k]) / (s1 - s0), 1) for k in cnt}
    rep[name] = dict(final=[round(v, 4) for v in p1[:3]] + [round(math.degrees(p1[5]), 2)] if p1 else None,
                     progress_x_m=round(p1[0] - p0[0], 4) if p0 and p1 else None,
                     dz_max_mm=round((max(p[2] for p in log) - p0[2]) * 1e3, 1) if log and p0 else None,
                     max_pitch_deg=round(max(abs(math.degrees(p[4])) for p in log), 2) if log else None,
                     rtf=round((s1 - s0) / (w1 - w0), 2), hz_sim=hz)
    print(name, rep[name], flush=True)
print('REPORT ' + json.dumps(dict(case=os.environ.get('CASE', ''), scen=rep)), flush=True)
os._exit(0)
