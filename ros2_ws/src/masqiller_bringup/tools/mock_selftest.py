#!/usr/bin/env python3
"""Functional self-test of masqiller_hardware against a running bring-up (mock:=true, or the real robot ON BLOCKS).

  ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=true sensors:=false [driver:=false]
  python3 tools/mock_selftest.py

Checks: homing finished, joint_states rate, width (one belt: mean of both commands, both joints equal, soft limit),
lift (lead-screw speed, soft limit), steering soft limit, drive via /cmd_vel (with swerve_driver) or direct wheel
commands, E-stop (/estop) stop + re-arm only from a zero command, and the wheel-command watchdog (driver:=false).
"""
import math
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray

W = ['front_left', 'front_right', 'rear_left', 'rear_right']


class T(Node):
    def __init__(self):
        super().__init__('masqiller_selftest')
        self.js, self.n_js, self.diag = {}, 0, {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.pub = {n: self.create_publisher(Float64MultiArray, f'/{n}_controller/commands', 10)
                    for n in ('width', 'lift', 'steering', 'wheel')}
        self.cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.estop = self.create_publisher(Bool, '/estop', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.results = []

    def on_js(self, m):
        self.n_js += 1
        for i, n in enumerate(m.name):
            self.js[n] = (m.position[i], m.velocity[i] if m.velocity else 0.0)

    def on_diag(self, m):
        for s in m.status:
            if s.name.startswith('masqiller_hardware'):
                self.diag = {kv.key: kv.value for kv in s.values}

    def spin_for(self, t, every=None):
        end = time.monotonic() + t
        while time.monotonic() < end:
            if every:
                every()
            rclpy.spin_once(self, timeout_sec=0.02)

    def p(self, j):
        return self.js.get(j, (math.nan, math.nan))[0]

    def v(self, j):
        return self.js.get(j, (math.nan, math.nan))[1]

    def check(self, name, ok, detail):
        self.results.append((name, ok))
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    def send(self, ctl, vals, t=0.0):
        self.pub[ctl].publish(Float64MultiArray(data=[float(x) for x in vals]))


def main():
    rclpy.init()
    n = T()
    driver = False
    t0 = time.monotonic()
    while time.monotonic() - t0 < 40 and n.diag.get('homing', '') != 'done':
        n.spin_for(0.5)
    driver = any(name == 'swerve_driver' for name, _ in n.get_node_names_and_namespaces())
    n.check('homing', n.diag.get('homing') == 'done', f"diagnostics homing={n.diag.get('homing')!r}")
    c0 = n.n_js
    n.spin_for(2.0)
    rate = (n.n_js - c0) / 2.0
    n.check('joint_states rate', rate > 80, f'{rate:.0f} Hz, {len(n.js)} joints')

    # width: one belt motor -> mean of the two commands on both joints; stages follow (mimic 0.25..0.75)
    n.send('width', [0.05, 0.03])
    n.spin_for(2.5)
    wl, wr = n.p('width_left_joint'), n.p('width_right_joint')
    n.check('width mean', abs(wl - 0.04) < 0.003 and abs(wl - wr) < 1e-9, f'left {wl:.4f} right {wr:.4f} (want 0.040 both)')
    s3 = n.p('right_width_stage3_joint')
    n.check('width cascade (mimic)', abs(s3 - 0.75 * wl) < 1e-6, f'right stage3 {s3:.4f} = 0.75 x {wl:.4f}')
    n.send('width', [0.5, 0.5])
    n.spin_for(3.0)
    wl = n.p('width_left_joint')
    n.check('width soft limit', 0.100 < wl <= 0.1051, f'{wl:.4f} (URDF max 0.108, soft max 0.105)')

    # lift: lead-screw speed 0.012 m/s and soft limit 0.079
    l0 = n.p('front_left_lift_joint')
    n.send('lift', [0.08 + 0.05] * 4)
    n.spin_for(2.0)
    l1 = n.p('front_left_lift_joint')
    speed = (l1 - l0) / 2.0
    n.check('lift speed', 0.009 < speed < 0.0125, f'{speed * 1000:.1f} mm/s (screw 12 mm/s)')
    n.spin_for(6.0)
    l2 = n.p('front_left_lift_joint')
    n.check('lift soft limit', 0.077 < l2 <= 0.0791, f'{l2:.4f} m (URDF 0.080, soft 0.079)')
    n.send('lift', [0.0] * 4)

    if not driver:
        n.send('steering', [math.pi / 2] * 4)
        n.spin_for(1.5)
        s = n.p('front_left_steer_joint')
        n.check('steer soft limit', 1.53 < s <= 1.5451, f'{s:.4f} rad (URDF 1.5708, soft 1.5448)')
        n.send('steering', [0.0] * 4)
        n.spin_for(1.0)
        # drive + watchdog: commands at 20 Hz, then silence
        n.spin_for(1.5, every=lambda: n.send('wheel', [5.0] * 4))
        v = n.v('front_left_wheel_joint')
        n.check('wheel velocity', abs(v - 5.0) < 0.3, f'{v:.2f} rad/s (cmd 5.0)')
        n.spin_for(1.2)   # no more wheel commands
        v = n.v('front_left_wheel_joint')
        n.check('wheel watchdog (no command 0.5 s)', abs(v) < 0.2, f'{v:.2f} rad/s after 1.2 s of silence')
        drive = lambda: n.send('wheel', [5.0] * 4)  # noqa: E731
        drive_zero = lambda: n.send('wheel', [0.0] * 4)  # noqa: E731
    else:
        tw = Twist()
        tw.linear.x = 0.2
        drive = lambda: n.cmd_vel.publish(tw)  # noqa: E731
        drive_zero = lambda: n.cmd_vel.publish(Twist())  # noqa: E731
        n.spin_for(3.0, every=drive)
        v = n.v('front_left_wheel_joint')
        n.check('drive /cmd_vel 0.2 m/s', abs(v - 5.0) < 0.4, f'wheel {v:.2f} rad/s (want 0.2/0.04 = 5)')

    # E-stop: wheels stop while commands keep coming; release with a non-zero command -> still stopped (not armed)
    n.spin_for(1.0, every=drive)
    n.estop.publish(Bool(data=True))
    n.spin_for(1.0, every=drive)
    v = n.v('front_left_wheel_joint')
    n.check('E-stop stops wheels', abs(v) < 0.2, f'{v:.2f} rad/s, diag sw_estop={n.diag.get("sw_estop")}')
    n.estop.publish(Bool(data=False))
    n.spin_for(1.0, every=drive)
    v = n.v('front_left_wheel_joint')
    n.check('no restart on release with non-zero command', abs(v) < 0.2, f'{v:.2f} rad/s')
    n.spin_for(0.6, every=drive_zero)
    n.spin_for(2.0, every=drive)
    v = n.v('front_left_wheel_joint')
    n.check('re-armed after a zero command', abs(v - 5.0) < 0.5, f'{v:.2f} rad/s')
    n.spin_for(0.5, every=drive_zero)
    n.send('width', [0.0, 0.0])

    bad = [r for r, ok in n.results if not ok]
    print(f'\n{len(n.results) - len(bad)}/{len(n.results)} passed' + (f'; FAILED: {bad}' if bad else ''))
    n.destroy_node()
    rclpy.try_shutdown()
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
