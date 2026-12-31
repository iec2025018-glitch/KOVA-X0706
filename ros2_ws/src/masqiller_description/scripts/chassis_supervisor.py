#!/usr/bin/env python3
"""Opt-in chassis feedback node (spawn_masqiller.launch.py chassis_feedback:=true or env MASQ_CHASSIS_FEEDBACK=true).

Sits between the width command and the driver, and between cmd_vel and the driver.
Publishes /chassis/width_measured (total track, m), /chassis/leg_height (m), /chassis/status (JSON, 2 Hz),
/chassis/report (JSON on every new mismatch: commanded, measured, why, proposed action). The rover is held until the
commander answers on /chassis/ack (String: 'ignore <part>' | 'hold <part>' | 'reset'); /chassis/reset (Empty) also
clears faults. Parts: 'width', '<leg> lift|steer|wheel|sensor'. Widths are total track in reports, lifts m, steer rad,
wheels rad/s. The suspension is passive (no command), so it has no mismatch to report.
"""
import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, Float64MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import chassis_feedback_core as cf  # noqa: E402
import width_sensor_core as wc  # noqa: E402

STEERS = [f'{leg}_steer_joint' for leg in cf.LEGS]
LIFTS = [f'{leg}_lift_joint' for leg in cf.LEGS]
WHEELS = [f'{leg}_wheel_joint' for leg in cf.LEGS]


class Supervisor(Node):
    def __init__(self):
        super().__init__('chassis_supervisor')
        P = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        width_in = P('width_in', '/track_width_offset')
        cmd_in, cmd_out = P('cmd_in', '/cmd_vel'), P('cmd_out', '/cmd_vel_chassis')
        self.pub_w = self.create_publisher(Float64, '/track_width_offset_checked', 10)
        self.pub_cmd = self.create_publisher(Twist, cmd_out, 10)
        self.pub_meas = self.create_publisher(Float64, '/chassis/width_measured', 10)
        self.pub_leg = self.create_publisher(Float64MultiArray, '/chassis/leg_height', 10)
        self.pub_status = self.create_publisher(String, '/chassis/status', 10)
        self.pub_report = self.create_publisher(String, '/chassis/report', 10)
        self.create_subscription(Float64, width_in, lambda m: self.width.set_target(m.data)
                                 if math.isfinite(m.data) else None, 10)
        self.create_subscription(Twist, cmd_in, self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Float64, '/width_sensor/ratio', self.on_ratio, 20)
        self.create_subscription(Float64MultiArray, '/leg_height_sensor/raw', self.on_leg, 20)
        for name, topic in (('lift', '/lift_controller/commands'), ('steer', '/steering_controller/commands'),
                            ('wheel', '/wheel_controller/commands')):
            self.create_subscription(Float64MultiArray, topic, lambda m, n=name: self.cmds.__setitem__(n, list(m.data)),
                                     10)
        self.create_subscription(Empty, '/chassis/reset', lambda m: self.reset(), 10)
        self.create_subscription(String, '/chassis/ack', self.on_ack, 10)
        self.acks = cf.Acks()
        self.parts = ['width'] + [f'{leg} {k}' for leg in cf.LEGS for k in ('lift', 'steer', 'wheel', 'sensor')]
        self.js, self.vel, self.cmds, self.legs, self.t_leg = {}, {}, {}, None, None
        self.reset()
        self.create_timer(0.1, self.tick)
        self.create_timer(0.5, self.status)
        self.get_logger().info(f'chassis feedback on: width {width_in} -> /track_width_offset_checked, '
                               f'drive {cmd_in} -> {cmd_out}')

    def reset(self):
        target = self.width.target if hasattr(self, 'width') else None
        self.width = cf.WidthController()
        if target is not None:
            self.width.set_target(target)
        self.checker = wc.Checker(tol=10.0)         # wire / jump / stale checks; disagreement is corrected, not faulted
        self.meas = self.t_meas = None
        self.mon = {f'{leg} lift': cf.StuckMonitor(0.004, 0.002, 1.5) for leg in cf.LEGS}
        self.mon.update({f'{leg} steer': cf.StuckMonitor(0.08, 0.02, 1.0) for leg in cf.LEGS})
        self.wheel_t = [None] * 4
        self.w_ref, self.t_w_moved = None, 0.0
        self.wheel_held = [False] * 4
        if hasattr(self, 'acks'):
            self.acks.ignored.clear()
        self.leg_t = [None] * 4
        self.leg_fault = [False] * 4
        self.problems = {}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.pub_cmd.publish(Twist() if self.stopped() else m)

    def on_js(self, m):
        for i, n in enumerate(m.name):
            self.js[n] = m.position[i]
            if i < len(m.velocity):
                self.vel[n] = m.velocity[i]
        ql, qr = self.js.get('width_left_joint'), self.js.get('width_right_joint')
        if ql is not None and qr is not None and self.now() > 0.0:
            self.checker.set_steps(ql, qr, self.now())

    def on_ratio(self, m):
        t = self.now()
        if t <= 0.0:                # sim clock not received yet: a 0 stamp would look stale a moment later
            return
        track = self.checker.sample(m.data, t)
        if track is not None:
            self.meas, self.t_meas = 0.5 * (track - 0.476), t
            self.pub_meas.publish(Float64(data=track))

    def on_leg(self, m):
        self.legs, self.t_leg = list(m.data), self.now()
        self.pub_leg.publish(Float64MultiArray(data=m.data))

    def on_ack(self, m):
        ok, part = self.acks.command(m.data, self.parts)
        if not ok:
            self.get_logger().warning(f'/chassis/ack not understood: {m.data!r}; parts: {self.parts}')
            return
        if part == 'reset':
            self.reset()
        self.get_logger().info(f'commander: {m.data}')

    def stopped(self):
        holding = [k for k, mon in self.mon.items() if mon.stuck]
        holding += [f'{leg} wheel' for i, leg in enumerate(cf.LEGS) if self.wheel_held[i]]
        holding += [f'{leg} sensor' for i, leg in enumerate(cf.LEGS) if self.leg_fault[i]]
        if self.width.stop_rover:
            holding.append('width')
        return self.acks.stop(holding)

    def joint_w(self):
        ql, qr = self.js.get('width_left_joint'), self.js.get('width_right_joint')
        return None if ql is None or qr is None else 0.5 * (ql + qr)

    def problem(self, part, state, target=None, meas=None, reason=''):
        key = part
        if self.problems.get(key, {}).get('state') == state:
            return
        self.publish_problem(key, cf.report(part, state, target, meas, reason))

    def publish_problem(self, key, r):
        self.problems[key] = r
        self.pub_report.publish(String(data=json.dumps(r)))
        self.get_logger().warning(f"{r['message']}. {r['action']}")

    def tick(self):
        t, joint = self.now(), self.joint_w()
        if joint is None or t <= 0.0:
            return
        if self.checker.tick(t) or self.checker.fault:
            self.width.fault('sensor', joint)
        meas = self.meas if self.t_meas is not None and t - self.t_meas < 0.3 else None
        cmd = self.width.step(meas, joint, t)
        if cmd is not None:
            self.pub_w.publish(Float64(data=float(cmd)))
        w = self.width
        if w.state == 'OK':
            self.problems.pop('width', None)
        else:
            tr = lambda x: None if x is None else round(0.476 + 2.0 * x, 4)  # noqa: E731
            if self.problems.get('width', {}).get('state') != w.state:
                r = cf.report('width', w.state, w.target, meas, w.reason)
                r.update(commanded=tr(w.target), measured=tr(meas))
                if self.checker.fault:
                    r['why'] += f' ({self.checker.fault})'
                    r['message'] += f' ({self.checker.fault})'
                self.publish_problem('width', r)
        self.check_joints(t)
        if self.stopped():
            self.pub_cmd.publish(Twist())           # keeps the driver stopped even with no new cmd_vel

    def check_joints(self, t):
        # the driver commands the wheels to follow a width change (and may hold them meanwhile): judge wheels only
        # once the width has been at rest for 1 s
        jw = self.joint_w()
        if self.width.state != 'OK' or self.w_ref is None or abs(jw - self.w_ref) > 0.002:
            self.w_ref, self.t_w_moved = jw, t
        width_moving = t - self.t_w_moved < 1.0
        for i, leg in enumerate(cf.LEGS):
            lift = self.js.get(LIFTS[i])
            if self.legs is not None and lift is not None and t - self.t_leg < 0.5:
                if cf.leg_disagrees(self.legs[i], lift):
                    self.leg_t[i] = self.leg_t[i] or t
                    if t - self.leg_t[i] >= 0.5:
                        self.leg_fault[i] = True
                        self.problem(f'{leg} sensor', 'FAULT', lift,
                                     self.legs[i] if math.isfinite(self.legs[i]) else None)
                else:
                    self.leg_t[i] = None
                    lift = self.legs[i]             # healthy sensor: judge the lift by the measured height
            for name, meas in (('lift', lift), ('steer', self.js.get(STEERS[i]))):
                cmd = self.cmds.get(name)
                key = f'{leg} {name}'
                if meas is None or cmd is None or len(cmd) != 4:
                    continue
                mon = self.mon[key]
                if mon.update(cmd[i], meas, t):
                    self.problem(key, 'FAULT' if mon.latched else 'STUCK', cmd[i], meas)
                else:
                    self.problems.pop(key, None)
            cmd, vel = self.cmds.get('wheel'), self.vel.get(WHEELS[i])
            key = f'{leg} wheel'
            if not width_moving and cmd and len(cmd) == 4 and vel is not None and abs(cmd[i]) > 1.0 and abs(vel) < 0.15 * abs(cmd[i]):
                self.wheel_t[i] = self.wheel_t[i] or t
                if t - self.wheel_t[i] >= 1.0:
                    self.wheel_held[i] = True          # latched: stopping zeroes the command and would hide it
                    self.problem(key, 'STUCK', cmd[i], vel)
            else:
                self.wheel_t[i] = None
                if not self.wheel_held[i]:
                    self.problems.pop(key, None)

    def status(self):
        w = self.width
        self.pub_status.publish(String(data=json.dumps(dict(
            t=round(self.now(), 2), rover_stopped=self.stopped(), ignored=sorted(self.acks.ignored), width_state=w.state, width_reason=w.reason,
            width_target=w.target, width_measured=self.meas, width_cmd=w.cmd, trim=round(w.trim, 4),
            tries=w.tries, corrections=w.corrections, leg_height=self.legs, problems=list(self.problems.values())))))


def main():
    rclpy.init()
    try:
        rclpy.spin(Supervisor())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
