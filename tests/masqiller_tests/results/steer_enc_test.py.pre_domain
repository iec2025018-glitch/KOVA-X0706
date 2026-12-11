"""Steering-encoder study: scrub-heavy driving scenarios on validation_courses (run inside harness.sh).

Scenarios (robot teleported to each start pose with /world/<w>/set_pose; same /cmd_vel script in every config):
  reversals  C0 flat: the travel direction jumps between 0 / 90 / -45 / +45 / -60 / +60 deg every 1.1 s, so the
             modules swing up to 135 deg while the wheels are held by the driver's steer gate (pure tyre scrub)
  spin       C0 flat: spin in place (+-1.5 rad/s) alternating with short translations (module swings of 30-120 deg)
  kerb       C3 step_75: drive into the 75 mm step, keep pushing and steer +-45 / 0 / 90 deg against the kerb face
Records to data/<TAG>.jsonl: joint states (truth), /joint_states_hw (what the board reports, if the stepper model
runs), steering commands, /steer_encoders, /stepper_model/state, /odom pose, marks; gz ground truth to
data/<TAG>_gt.jsonl (gt_logger.py, gz-transport).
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
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

HERE = os.path.dirname(os.path.abspath(__file__))
DOM = os.environ.get('ROS_DOMAIN_ID', '')
PART = os.environ.get('GZ_PARTITION', '')
assert DOM == '106' and PART.startswith('enc_'), (DOM, PART)
TAG = os.environ.get('TAG', 'enc')
WORLD = 'validation_courses'

V = 0.25


def dirs(angles_deg, dur, v=V):
    return [(dur, v * math.cos(math.radians(a)), v * math.sin(math.radians(a)), 0.0) for a in angles_deg]


SCEN = {
    'reversals': ((0.0, 0.0, 0.12, 0.0), 3.0,
                  dirs([0, 90, -45, 45, -60, 60, 0, 90, -45, 45, -60, 60, 0, 90, 0, -90, 45, -45], 1.1)
                  + [(2.0, 0, 0, 0)]),
    'spin': ((0.0, 0.0, 0.12, 0.0), 3.0,
             [(3.0, 0, 0, 1.5), (1.0, 0.2, 0, 0), (3.0, 0, 0, -1.5), (1.0, 0, 0.2, 0), (3.0, 0, 0, 1.5),
              (1.0, -0.2, 0, 0), (3.0, 0, 0, -1.5), (1.0, 0, -0.2, 0), (2.0, 0.15, 0, 1.0), (2.0, 0.15, 0, -1.0),
              (2.0, 0, 0, 0)]),
    'kerb': ((0.0, -10.0, 0.12, 0.0), 3.0,
             [(7.0, 0.15, 0, 0)]
             + [(1.2, 0.1, 0.1, 0), (1.2, 0.1, -0.1, 0)] * 3
             + [(1.2, 0.1, 0, 0), (1.2, 0.0, 0.15, 0)] * 3
             + [(1.5, 0, 0, 0.8), (1.5, 0, 0, -0.8)]
             + [(2.0, 0, 0, 0)]),
}


def start(cmd, name):
    log = open(os.path.join(HERE, 'logs', f'{name}_{TAG}.log'), 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    p._log = log
    return p


def _ours(pid):
    try:
        env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
    except OSError:
        return False
    return f'ROS_DOMAIN_ID={DOM}'.encode() in env and f'GZ_PARTITION={PART}'.encode() in env


def stop(p):
    """SIGINT the process group of p (each PID checked for our domain + partition), then SIGKILL."""
    pids = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                if os.getpgid(int(d)) == p.pid and _ours(int(d)):
                    pids.append(int(d))
            except OSError:
                pass
    for q in pids:
        try:
            os.kill(q, signal.SIGINT)
        except OSError:
            pass
    end = time.time() + 8
    while time.time() < end and any(os.path.exists(f'/proc/{q}') for q in pids):
        time.sleep(0.3)
    for q in pids:
        if os.path.exists(f'/proc/{q}') and _ours(q):
            try:
                os.kill(q, signal.SIGKILL)
            except OSError:
                pass
    p._log.close()


def set_pose(x, y, z, yaw):
    req = (f'name: "masqiller", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    out = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                         capture_output=True, text=True, timeout=30)
    return 'true' in out.stdout


KEEP = ('_steer_joint', '_wheel_joint', '_lift_joint')


def js_dict(m):
    idx = [k for k, n in enumerate(m.name) if n.endswith(KEEP)]
    g = lambda a, k: (a[k] if len(a) > k else None)  # noqa: E731
    return {m.name[k]: [g(m.position, k), g(m.velocity, k), g(m.effort, k)] for k in idx}


class Rec(Node):
    def __init__(s):
        super().__init__('enc_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.buf = []
        s.lock = threading.Lock()
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        S = s.create_subscription
        S(JointState, '/joint_states', lambda m: s.rec('js', js_dict(m)), 50)
        S(JointState, '/joint_states_hw', lambda m: s.rec('jshw', js_dict(m)), 50)
        S(JointState, '/steer_encoders', lambda m: s.rec('enc', list(m.position)), 50)
        S(Float64MultiArray, '/steering_controller/commands', lambda m: s.rec('scmd', list(m.data)), 50)
        S(Float64MultiArray, '/steering_controller/stepper', lambda m: s.rec('strue', list(m.data)), 50)
        S(String, '/stepper_model/state', lambda m: s.rec('stp', json.loads(m.data)), 20)
        S(Odometry, '/odom', s.on_odom, 20)

    def on_odom(s, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        s.rec('odom', [p.x, p.y, 2 * math.atan2(q.z, q.w)])

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def rec(s, k, d):
        with s.lock:
            s.buf.append((s.now(), k, d))

    def drain(s):
        with s.lock:
            b, s.buf = s.buf, []
        return b


def main():
    names = sys.argv[1].split(',') if len(sys.argv) > 1 and sys.argv[1] else list(SCEN)
    rclpy.init()
    n = Rec()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t_end = time.time() + 120
    while n.count_subscribers('/cmd_vel') == 0 and time.time() < t_end:
        time.sleep(0.2)
    open(os.path.join(HERE, 'data', f'{TAG}_gt.jsonl'), 'w').close()
    procs = [start(['python3', os.path.join(HERE, 'gt_logger.py'), os.path.join(HERE, 'data', f'{TAG}_gt.jsonl')], 'gt')]
    out = open(os.path.join(HERE, 'data', f'{TAG}.jsonl'), 'w')

    def pub(v):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = map(float, v)
        n.cmd.publish(m)

    def sim_sleep(dt, v=(0, 0, 0)):
        t0 = n.now()
        while n.now() - t0 < dt:
            pub(v)
            time.sleep(0.02)

    def flush(scen):
        for t, k, d in n.drain():
            out.write(json.dumps([round(t, 4), k, d, scen]) + '\n')
        out.flush()

    try:
        sim_sleep(float(os.environ.get('PRE_SETTLE', '4.0')))    # homing (stepper model) happens here
        flush('startup')
        for name in names:
            (x, y, z, yaw), settle, segs = SCEN[name]
            sim_sleep(0.5)
            ok = set_pose(x, y, z, yaw)
            n.drain()
            out.write(json.dumps([round(n.now(), 4), 'scenario', dict(name=name, pose=[x, y, z, yaw], segs=segs,
                                                                       set_pose=ok), name]) + '\n')
            w0 = time.time()
            sim_sleep(settle)
            flush(name)
            n.rec('mark', dict(ev='drive'))
            for dur, vx, vy, wz in segs:
                n.rec('mark', dict(ev='seg', v=[vx, vy, wz]))
                t0 = n.now()
                while n.now() - t0 < dur:
                    pub((vx, vy, wz))
                    time.sleep(0.02)
                    if time.time() - w0 > 600:
                        break
                flush(name)
            n.rec('mark', dict(ev='end'))
            flush(name)
            print(f'{name}: done ({time.time() - w0:.0f} s wall)', flush=True)
    finally:
        out.close()
        for p in procs[::-1]:
            stop(p)
        ex.shutdown()
    print('REPORT done')


if __name__ == '__main__':
    main()
