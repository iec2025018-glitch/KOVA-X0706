#!/usr/bin/env python3
"""Maneuver set for the lite-vs-Gazebo rough-terrain validation (lite2). Runs inside harness_w.sh, like rough_traj.py.

Settles 6 s, then plays SCHEDULE (separated maneuvers with stops: forward, spin +, crab left / right, arc, reverse,
spin -) and logs every 20 ms of sim time: command, ground-truth pose (gz transport /world/<w>/pose/info), measured
steering angles and wheel speeds (/joint_states), the swerve driver's outputs (/steering_controller/commands,
/wheel_controller/commands), the motor model's output (/wheel_controller/motor) and the pack voltage
(/battery_state), wheel + steer joint efforts and /motor_model/state (load, available torque, cap). JSONL to $OUT; prints 'REPORT {...}'; exits with os._exit(0) (gz.transport + rclpy teardown crash).
"""
import json
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Float64MultiArray, String
from gz.transport import Node as GzNode
from gz.msgs.pose_v_pb2 import Pose_V

W = os.environ.get('WORLD', 'challenge')
OUT = os.environ['OUT']
SPOT = os.environ.get('SPOT', '')
# (duration s, vx, vy, wz), body frame
SCHEDULE = [(1.0, 0, 0, 0), (3.0, 0.2, 0, 0), (1.5, 0, 0, 0), (4.0, 0, 0, 0.5), (1.5, 0, 0, 0),
            (3.0, 0, 0.2, 0), (1.5, 0, 0, 0), (3.0, 0, -0.2, 0), (1.5, 0, 0, 0), (4.0, 0.15, 0, 0.4),
            (1.5, 0, 0, 0), (3.0, -0.2, 0, 0), (3.0, 0, 0, -0.5), (1.5, 0, 0, 0)]
STEER = ['front_left_steer_joint', 'front_right_steer_joint', 'rear_left_steer_joint', 'rear_right_steer_joint']
WHEEL = ['front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint']

lock = threading.Lock(); st = dict(pose=None, js=None, eff=None, scmd=None, wcmd=None, wmot=None, vbat=None, mm=None)


def on_pose(msg):
    try:
        for p in msg.pose:
            if p.name == 'masqiller':
                q = p.orientation; t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                with lock:
                    st['pose'] = (t, p.position.x, p.position.y, p.position.z, q.w, q.x, q.y, q.z)
                return
    except Exception:          # never let an exception escape into the gz.transport callback (abort at teardown)
        pass


gzn = GzNode(); gzn.subscribe(Pose_V, f'/world/{W}/pose/info', on_pose)
rclpy.init(); n = Node('rough_set', parameter_overrides=[Parameter('use_sim_time', value=True)])
pub = n.create_publisher(Twist, '/cmd_vel', 10)


def on_js(m):
    d = dict(zip(m.name, zip(m.position, m.velocity)))
    if all(k in d for k in STEER + WHEEL):
        e = dict(zip(m.name, m.effort)) if len(m.effort) == len(m.name) else {}
        with lock:
            st['js'] = ([d[k][0] for k in STEER], [d[k][1] for k in WHEEL])
            st['eff'] = [round(e[k], 4) for k in WHEEL + STEER] if e else None


def keep(key):
    def cb(m):
        with lock:
            st[key] = list(m.data)
    return cb


def on_mm(m):
    try:
        j = json.loads(m.data)
        with lock:
            st['mm'] = dict(tl=j.get('tau_load'), ta=j.get('tau_avail'), wmax=j.get('w_max'), lim=j.get('limited'),
                            i=j.get('i_motor'))
    except Exception:
        pass


def on_bat(m):
    with lock:
        st['vbat'] = float(m.voltage)


n.create_subscription(JointState, '/joint_states', on_js, 50)
n.create_subscription(Float64MultiArray, '/steering_controller/commands', keep('scmd'), 20)
n.create_subscription(Float64MultiArray, '/wheel_controller/commands', keep('wcmd'), 20)
n.create_subscription(Float64MultiArray, '/wheel_controller/motor', keep('wmot'), 20)
n.create_subscription(BatteryState, '/battery_state', on_bat, 10)
n.create_subscription(String, '/motor_model/state', on_mm, 10)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
end = time.time() + 120
while (n.count_subscribers('/cmd_vel') == 0 or now() < 1 or st['pose'] is None) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
os.makedirs(os.path.dirname(OUT), exist_ok=True); f = open(OUT, 'w')


def run(sec, vx, vy, wz, log):
    t = Twist(); t.linear.x = float(vx); t.linear.y = float(vy); t.angular.z = float(wz); t0 = now(); last = -1.0
    while now() - t0 < sec:
        pub.publish(t); rclpy.spin_once(n, timeout_sec=0.005)
        if log and now() - last >= 0.02:
            last = now()
            with lock:
                s = dict(st)
            if s['pose'] and s['js']:
                f.write(json.dumps(dict(t=round(now(), 4), cmd=[vx, vy, wz], pose=s['pose'], steer=s['js'][0],
                                        wheel=s['js'][1], scmd=s['scmd'], wcmd=s['wcmd'], wmot=s['wmot'],
                                        vbat=s['vbat'], eff=s['eff'], mm=s['mm'])) + '\n')


run(6.0, 0, 0, 0, False)
with lock:
    p0 = st['pose']
f.write(json.dumps(dict(start=p0, schedule=SCHEDULE, spot=SPOT, world=W)) + '\n')
for seg in SCHEDULE:
    run(*seg, True)
f.close()
with lock:
    p1 = st['pose']
print('REPORT ' + json.dumps(dict(out=OUT, spot=SPOT, start=p0, end=p1)), flush=True)
sys.stdout.flush(); sys.stderr.flush()
os._exit(0)
