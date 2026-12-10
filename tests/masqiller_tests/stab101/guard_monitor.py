#!/usr/bin/env python3
"""Sidecar: logs the stability guard's state/margin and how often it altered /cmd_vel. Writes OUT json every 2 s."""
import json, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, String
from sensor_msgs.msg import Imu

OUT = os.environ.get('OUT', 'guard_monitor.json')
rclpy.init()
n = Node('guard_monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = dict(states={}, margin_min=None, margin_min_t=None, cmd_in=0, cmd_altered=0, transitions=[], max_tilt=0.0,
          last_state=None, last_margin=None, last_rp=None)
last_in = [None]
def now(): return n.get_clock().now().nanoseconds * 1e-9
def on_state(m):
    st['states'][m.data] = st['states'].get(m.data, 0) + 1
    if m.data != st['last_state']:
        st['transitions'].append([round(now(), 2), m.data, None if st['last_margin'] is None else round(st['last_margin'], 2)])
        st['last_state'] = m.data
def on_margin(m):
    st['last_margin'] = m.data
    if st['margin_min'] is None or m.data < st['margin_min']:
        st['margin_min'], st['margin_min_t'] = m.data, round(now(), 2)
def on_in(m): last_in[0] = (m.linear.x, m.linear.y, m.angular.z); st['cmd_in'] += 1
def on_out(m):
    if last_in[0] is not None and max(abs(a - b) for a, b in zip(last_in[0], (m.linear.x, m.linear.y, m.angular.z))) > 1e-6:
        st['cmd_altered'] += 1
def on_imu(m):
    q = m.orientation
    r = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
    p = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
    st['last_rp'] = [round(r, 2), round(p, 2)]
    st['max_tilt'] = max(st['max_tilt'], abs(r), abs(p))
n.create_subscription(String, '/stability/state', on_state, 10)
n.create_subscription(Float64, '/stability/margin_deg', on_margin, 10)
n.create_subscription(Twist, '/cmd_vel', on_in, 10)
n.create_subscription(Twist, '/cmd_vel_safe', on_out, 10)
n.create_subscription(Imu, '/imu/data', on_imu, 10)
t_w = time.time()
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t_w > 2:
        t_w = time.time(); json.dump(st, open(OUT, 'w'), indent=1)
