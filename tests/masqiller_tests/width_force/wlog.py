#!/usr/bin/env python3
"""Log width command vs joint position during a course run. args: out.csv"""
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

rclpy.init(); n = Node('wlog'); c = [None, None]; last = [0.0]
f = open(sys.argv[1], 'w', buffering=1); f.write('t,cmd_l,cmd_r,pos_l,pos_r\n')
def cmd(m): c[0], c[1] = m.data[0], m.data[1]
def js(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if t - last[0] < 0.05 or c[0] is None: return
    d = dict(zip(m.name, m.position))
    if 'width_left_joint' in d:
        last[0] = t; f.write(f"{t:.2f},{c[0]:.4f},{c[1]:.4f},{d['width_left_joint']:.4f},{d['width_right_joint']:.4f}\n")
n.create_subscription(Float64MultiArray, '/width_controller/commands', cmd, 20)
n.create_subscription(JointState, '/joint_states', js, 20)
try: rclpy.spin(n)
except BaseException: pass
