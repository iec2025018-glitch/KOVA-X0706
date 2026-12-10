#!/usr/bin/env python3
"""Degree-of-freedom demonstration for masqiller in a running, visible world.

Drives every actuated DoF one at a time, prints each step, keeps the GUI camera on the robot, and records
what each joint group actually did (JSON at the end). Env: ROS_DOMAIN_ID / GZ_PARTITION of the session.

masqiller DoF: 6 floating body + 4 drive + 4 steer + 4 lift + width (1 on the real robot, left/right
separate in sim) + 4 passive springs = 23 real / 24 sim; 19 more joints are coupled (10 belt-cascade
stages, 8 4-bar arms, right arm = left arm on the real robot).
"""
import json, math, os, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

L = ['front_left', 'front_right', 'rear_left', 'rear_right']
V = 0.2


class Demo(Node):
    def __init__(s):
        super().__init__('dof_demo', parameter_overrides=[Parameter('use_sim_time', value=True)])
        s.cmd = s.create_publisher(Twist, '/cmd_vel', 10)
        s.wid = s.create_publisher(Float64, '/track_width_offset', 10)
        s.lift = s.create_publisher(Float64MultiArray, '/lift_controller/commands', 10)
        s.js = None; s.log = []; s.step_name = ''
        s.create_subscription(JointState, '/joint_states', s.on_js, 20)

    def on_js(s, m):
        s.js = dict(zip(m.name, m.position)); s.log.append((s.step_name, s.js))

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def camera(s):
        subprocess.Popen(['gz', 'service', '-s', '/gui/move_to', '--reqtype', 'gz.msgs.StringMsg', '--reptype',
                          'gz.msgs.Boolean', '--timeout', '3000', '--req', 'data: "masqiller"'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def step(s, name, sim_s, vel=(0, 0, 0), vel_fn=None, width=None, lift=None):
        s.step_name = name
        print(f'\n>>> {name}', flush=True)
        s.camera()
        t0 = s.now()
        while s.now() - t0 < sim_s:
            t = Twist()
            vx, vy, wz = vel_fn(s.now() - t0) if vel_fn else vel
            t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
            s.cmd.publish(t)
            if width is not None: s.wid.publish(Float64(data=float(width)))
            if lift is not None: s.lift.publish(Float64MultiArray(data=[float(v) for v in lift]))
            rclpy.spin_once(s, timeout_sec=0.02)


def main():
    rclpy.init(); d = Demo()
    end = time.time() + 120
    while (d.count_subscribers('/cmd_vel') == 0 or d.js is None) and time.time() < end:
        rclpy.spin_once(d, timeout_sec=0.1)
    print('masqiller DoF demo: 23 DoF on the real robot (24 in sim) + 19 coupled joints', flush=True)
    r2 = V / math.sqrt(2)
    d.step('1  FORWARD', 3, (V, 0, 0))
    d.step('2  BACKWARD', 3, (-V, 0, 0))
    d.step('3  CRAB LEFT (all 4 wheels steer +90 deg)', 3, (0, V, 0))
    d.step('4  CRAB RIGHT (all 4 wheels steer -90 deg)', 3, (0, -V, 0))
    d.step('5  DIAGONAL front-left', 2.5, (r2, r2, 0))
    d.step('6  DIAGONAL front-right', 2.5, (r2, -r2, 0))
    d.step('7  DIAGONAL back-left', 2.5, (-r2, r2, 0))
    d.step('8  DIAGONAL back-right', 2.5, (-r2, -r2, 0))
    d.step('9  STEERING SWEEP: drive direction turns a full circle, body keeps facing the same way', 12,
           vel_fn=lambda t: (V * math.cos(2 * math.pi * t / 12), V * math.sin(2 * math.pi * t / 12), 0))
    d.step('10 SPIN IN PLACE counter-clockwise (zero radius)', 4, (0, 0, 0.6))
    d.step('11 SPIN IN PLACE clockwise', 4, (0, 0, -0.6))
    d.step('12 ARC TURN (drive + turn)', 4, (V, 0, 0.5))
    d.step('13 DRIVE + ROTATE at once (holonomic)', 5, (0, V, 0.4))
    d.step('14 WIDTH: EXPAND chassis to full (+108 mm per side; belt-cascade stages slide)', 5, width=0.108)
    d.step('15 WIDTH: COMPRESS chassis to minimum (-120 mm per side)', 6, width=-0.12)
    d.step('16 WIDTH: back to home', 4, width=0.0)
    d.step('17 RIDE HEIGHT: all 4 lifts UP (80 mm, lead screws 12 mm/s)', 8, lift=[0.08] * 4)
    d.step('18 RIDE HEIGHT: all 4 lifts DOWN', 8, lift=[0.0] * 4)
    for i, n in enumerate(L):
        c = [0.0] * 4; c[i] = 0.05
        d.step(f'{19 + 2 * i} SINGLE CORNER LIFT {n.replace("_", " ").upper()} up 50 mm (springs on the other corners take the load)', 5, lift=c)
        d.step(f'{20 + 2 * i} SINGLE CORNER LIFT {n.replace("_", " ").upper()} down', 5, lift=[0.0] * 4)
    d.step('27 DRIVE FORWARD WHILE EXPANDING (wheels roll with the arms)', 5, (V, 0, 0), width=0.108)
    d.step('28 CRAB WHILE COMPRESSING', 6, (0, V, 0), width=-0.12)
    d.step('29 HOME: stop, home width', 4, width=0.0)
    # what each joint group did
    def rng(keys):
        vals = [p[k] for _, p in d.log for k in keys if k in p]
        return [round(min(vals), 3), round(max(vals), 3)] if vals else None
    rep = {
        'steer_rad': {n: rng([f'{n}_steer_joint']) for n in L},
        'lift_m': {n: rng([f'{n}_lift_joint']) for n in L},
        'suspension_m': {n: rng([f'{n}_suspension_joint']) for n in L},
        'width_m': {'left': rng(['width_left_joint']), 'right': rng(['width_right_joint'])},
        'cascade_stage3_m': rng(['left_width_stage3_joint']),
        'arm_rad': rng([f'{n}_upper_arm_joint' for n in L]),
    }
    print('\nDEMO DONE')
    print('REPORT ' + json.dumps(rep), flush=True)
    d.cmd.publish(Twist()); d.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
